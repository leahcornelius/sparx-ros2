"""Package, install, test and roll back the Pi 3 motor guard.

On the PC, from a Git checkout, make a folder holding one commit's guard files
and their checksum list. Run this again whenever the guard changes:

    python3 -B deployment/guard_release.py release COMMIT FOLDER

Copy that folder to the Pi 3 and run the copy of this script inside it:

    sudo python3 -I FOLDER/deployment/guard_release.py check COMMIT FOLDER/SHA256SUMS
    sudo python3 -I FOLDER/deployment/guard_release.py test COMMIT FOLDER/SHA256SUMS
    sudo python3 -I FOLDER/deployment/guard_release.py install COMMIT FOLDER/SHA256SUMS
    sudo python3 -I FOLDER/deployment/guard_release.py rollback COMMIT

A version is known good once it passes the five-stop test on this robot. Only
then is a copy kept that rollback can use. Install and rollback leave the guard
stopped. Nothing here arms the motors, clears a stop latch or changes
calibration. ROBOT_CHECKS.md has the full procedure. The folder also holds the
other check tools that must run on the Pi.
"""
import argparse
import datetime
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import signal
import stat
import subprocess
import tempfile
import time

GUARD = "sparx-guard.service"
LEGACY = "sparx-base.service"
UNIT = "deployment/" + GUARD  # Path in the repository and in a release folder.
TTY = ("/dev/serial/by-id/"
       "usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0")
LIST = "SHA256SUMS"
PASSED = "PASSED.json"
# Copied from the checkout that makes the release, like this script. Not installed.
TOOLS = ("guard_release.py", "guard_preflight.py", "check_esp_watchdog.py", "esp_voltage.py")
STARTED = "ESP32 startup verified: disarmed and neutral."
STOPPED = "Shutdown: disarmed and neutral"
CYCLES = 5
STOP_LIMIT = 10  # Seconds. The old shutdown fault took 90.
# Ubuntu installs updates by itself, then needrestart restarts the services that
# use an updated library. This keeps the guard off that list.
NEEDRESTART = "$nrconf{override_rc}{qr(^sparx-guard\\.service$)} = 0;\n"
OWNER = 0

# service.py from every release before b8e6472. All of them can confuse a late
# ESP32 reply with a new one, which the five-stop test does not detect.
FAULTY = {
    "991589d73f044a17": "519c87a", "9c4478ab692d8b46": "49138c9",
    "b1f5fc5cf46d0758": "0483533", "9ebf45774a6ee08a": "0393a21",
    "04d0925db1d3736f": "b234d19",
}


class ReleaseError(Exception):
    pass


class UncleanStop(ReleaseError):
    pass


def digest(data):
    return hashlib.sha256(data).hexdigest()


def need(condition, message):
    if not condition:
        raise ReleaseError(message)


def output(*args, **kwargs):
    return subprocess.run(args, check=True, stdout=subprocess.PIPE, text=True,
                          timeout=120, **kwargs).stdout


# Making a release


def make_release(repo, revision, folder):
    """Export the guard from a commit, not from the working tree."""
    def git(*args):
        return subprocess.run(["git", "-C", repo, *args], check=True,
                              stdout=subprocess.PIPE).stdout

    commit = git("rev-parse", "--verify", revision + "^{commit}").decode().strip()
    names = git("ls-tree", "-r", "--name-only", commit, "--",
                "pi_guard", UNIT).decode().splitlines()
    # Studio keeps its own list beside its copy. It is not part of the guard.
    files = {name: git("show", f"{commit}:{name}") for name in names
             if Path(name).name != LIST}
    text = f"# commit {commit}\n" + "".join(
        f"{digest(data)}  {name}\n" for name, data in sorted(files.items()))
    Release(text, commit).check_files(files)
    folder.mkdir(parents=True)
    write_tree(folder, files)
    (folder / LIST).write_text(text)
    for name in TOOLS:
        shutil.copyfile(Path(__file__).with_name(name), folder / "deployment" / name)
    return commit


def write_tree(folder, files):
    for name, data in files.items():
        path = folder / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)
        path.chmod(0o644)


def flush(*paths):
    """Force files and folder entries to disk, so losing power cannot empty them."""
    for path in paths:
        handle = os.open(path, os.O_RDONLY)
        try:
            os.fsync(handle)
        finally:
            os.close(handle)


def flush_tree(folder):
    flush(*folder.rglob("*"), folder)


def uses_limits(files):
    return b"limits.json" in files.get("pi_guard/service.py", b"")


class Release:
    """One checksum list, for one commit."""

    def __init__(self, text, commit):
        header, *lines = text.splitlines() or [""]
        found = re.fullmatch(r"# commit ([0-9a-f]{40})", header)
        need(found, "The checksum list does not name its commit")
        self.text, self.commit = text, found[1]
        need(re.fullmatch(r"[0-9a-f]{7,40}", commit) and self.commit.startswith(commit),
             f"The checksum list is for commit {self.commit}, not {commit}")
        self.sums = {}
        for line in lines:
            entry = re.fullmatch(r"([0-9a-f]{64})  (\S+)", line)
            need(entry, f"Unreadable checksum line: {line}")
            name = entry[2]
            need(name == UNIT or (name.startswith("pi_guard/")
                                  and not {"..", ".", ""} & set(name.split("/"))),
                 f"Unexpected file in the checksum list: {name}")
            need(name not in self.sums, f"{name} is listed twice")
            self.sums[name] = entry[1]
        need({UNIT, "pi_guard/__init__.py", "pi_guard/service.py"} <= set(self.sums),
             "The checksum list is incomplete")
        fault = FAULTY.get(self.sums["pi_guard/service.py"][:16])
        need(not fault, f"Refusing the guard from {fault}. It has the stale-reply fault")

    def check_files(self, files):
        for name, expected in self.sums.items():
            need(name in files, f"{name} is missing")
            need(digest(files[name]) == expected, f"{name} does not match its checksum")
            if name.endswith(".py"):
                try:
                    compile(files[name], name, "exec")
                except (SyntaxError, ValueError) as error:
                    raise ReleaseError(f"{name} cannot run here: {error}") from error

    def load(self, folder):
        files = {name: (folder / name).read_bytes() for name in self.sums
                 if (folder / name).is_file()}
        self.check_files(files)
        return files


def read_list(path, commit):
    return Release(path.read_text(), commit)


# On the Pi


class Pi:
    def __init__(self, root=Path("/")):
        self.code = root / "opt/sparx-guard/pi_guard"
        self.system = root / "etc/systemd/system"
        self.unit = self.system / GUARD
        self.store = root / "var/backups/sparx-guard-releases"
        self.latch = root / "var/lib/sparx-guard/interlock.json"
        self.calibration = root / "etc/sparx-guard/base.yaml"
        self.limits = root / "etc/sparx-guard/limits.json"
        self.tty = root / TTY.lstrip("/")
        self.lock = root / "run/lock/sparx-guard-release.lock"
        self.needrestart = root / "etc/needrestart/conf.d/sparx-guard.conf"

    # Reading state

    def show(self, name=GUARD):
        text = output("systemctl", "--no-pager", "show", "--property=" + ",".join((
            "LoadState", "ActiveState", "MainPID", "Result", "InvocationID",
            "DropInPaths", "NeedDaemonReload", "UnitFileState")), name)
        return dict(line.split("=", 1) for line in text.splitlines())

    def installed(self):
        """Read every guard file on the Pi, including ones a release would not have."""
        files = {}
        need(not self.code.is_symlink() and not self.unit.is_symlink(),
             f"{self.code} or {self.unit} is a link. Inspect it first")
        for path in sorted(self.code.rglob("*")):
            if path.is_dir() and not path.is_symlink() or "__pycache__" in path.parts:
                continue
            need(path.is_file() and not path.is_symlink(),
                 f"{path} is a link or special file. Inspect it first")
            files["pi_guard/" + str(path.relative_to(self.code))] = path.read_bytes()
        if self.unit.is_file():
            files[UNIT] = self.unit.read_bytes()
        return files

    def path(self, name):
        return self.unit if name == UNIT else self.code / name.removeprefix("pi_guard/")

    def differences(self, release):
        files = self.installed()
        problems = []
        for name in sorted(set(files) | set(release.sums)):
            path = self.path(name)
            if name not in files:
                problems.append(f"{path} is missing")
            elif name not in release.sums:
                problems.append(f"{path} is not part of this release")
            elif digest(files[name]) != release.sums[name]:
                problems.append(f"{path} differs. Its SHA256 is {digest(files[name])}")
            else:
                problems += self.unsafe(path)
        # Part of the service can run as root, so nobody else may add files either.
        for folder in (self.code.parent, self.code, *self.code.rglob("*")):
            if folder.is_dir():
                problems += self.unsafe(folder)
        return problems

    @staticmethod
    def unsafe(path):
        info = path.stat()
        if info.st_uid != OWNER or info.st_mode & 0o022:
            return [f"{path} must be writable only by root"]
        return []

    def holders(self):
        """Process IDs that have the serial adapter open."""
        found = subprocess.run(["fuser", self.tty.resolve(strict=True)],
                               capture_output=True, text=True, timeout=15)
        if found.returncode == 1 and not (found.stdout + found.stderr).strip():
            return []
        pids = found.stdout.split()
        need(found.returncode == 0 and pids and all(pid.isdigit() for pid in pids),
             f"Cannot tell who has the serial port open: {found.stdout}{found.stderr}")
        return pids

    def one_writer(self, pid):
        """Only the guard may own or hold the serial port. pid is "0" when stopped."""
        mask = self.system / LEGACY
        need(mask.is_symlink() and os.readlink(mask) == "/dev/null",
             f"{LEGACY} is not masked with a link to /dev/null")
        state = self.show(LEGACY)
        need((state["LoadState"], state["ActiveState"], state["MainPID"])
             == ("masked", "inactive", "0"), f"{LEGACY} must be masked and inactive")
        need(self.tty.exists(), "The ESP32 serial adapter is not connected")
        self.check_tty()
        expected = [] if pid == "0" else [pid]
        found = self.holders()
        need(found == expected, f"Processes with the serial port open: {found or 'none'}. "
                                f"Expected: {expected or 'none'}")

    def check_tty(self):
        import grp
        import pwd
        info = self.tty.stat()
        need(stat.S_ISCHR(info.st_mode), "The serial adapter is not a character device")
        found = (pwd.getpwuid(info.st_uid).pw_name, grp.getgrgid(info.st_gid).gr_name,
                 stat.S_IMODE(info.st_mode))
        need(found == ("sparx-guard", "sparx-guard", 0o600),
             "The serial adapter must belong to sparx-guard with mode 0600. "
             f"Found {found[0]}:{found[1]} {found[2]:04o}")

    def require_stopped(self):
        state = self.show()
        need(state["ActiveState"] in ("inactive", "failed") and state["MainPID"] == "0",
             f"Stop the guard first: sudo systemctl stop {GUARD}")
        self.one_writer("0")

    def require_latched(self):
        try:
            latch = json.loads(self.latch.read_text())
        except (OSError, ValueError) as error:
            raise ReleaseError(f"Cannot read the software stop latch: {error}") from error
        need(latch.get("stop") is True and latch.get("require_arming_after_boot") is True,
             "Press Software stop in Studio first. It must stay latched for this test")

    def journal(self, invocation):
        return output("journalctl", "--no-pager", "-o", "cat",
                      "_SYSTEMD_INVOCATION_ID=" + invocation).splitlines()

    # needrestart

    def may_be_restarted(self):
        """True if this Pi runs needrestart without the override for the guard."""
        path = self.needrestart
        return path.parent.is_dir() and not (
            path.is_file() and path.read_text() == NEEDRESTART
            and not self.unsafe(path))

    def keep_running(self):
        if not self.may_be_restarted():
            return
        temp = self.needrestart.with_name(self.needrestart.name + ".new")
        temp.write_text(NEEDRESTART)
        temp.chmod(0o644)
        flush(temp)
        temp.replace(self.needrestart)
        flush(self.needrestart.parent)
        print(f"Updates will no longer restart the guard: wrote {self.needrestart}")

    # check

    def check(self, release):
        state = self.show()
        print(f"Guard is {state['ActiveState']}, PID {state['MainPID']}, "
              f"{state['UnitFileState'] or 'not installed'} at boot")
        print("Service drop-ins:", state["DropInPaths"] or "none")
        if self.calibration.is_file():
            print(f"{digest(self.calibration.read_bytes())}  {self.calibration}")
        problems = self.differences(release)
        if state["NeedDaemonReload"] == "yes":
            problems.append("systemd has not loaded the current service file")
        if self.may_be_restarted():
            problems.append(f"Automatic updates can restart the guard. {self.needrestart} "
                            "is missing or wrong. Run install again")
        if not problems:
            print(f"PASS: installed guard matches {release.commit}")
        try:
            self.one_writer(state["MainPID"])
            print("PASS: only the guard can use the serial port")
        except ReleaseError as error:
            problems.append(str(error))
        running = state["ActiveState"] == "active" and state["MainPID"] != "0"
        if not running:
            problems.append(f"The guard is not running. It is {state['ActiveState']}")
        if state["UnitFileState"] != "enabled":
            problems.append("The guard does not start at boot")
        if running and state["UnitFileState"] == "enabled":
            print("PASS: the guard is running and starts at boot")
        need(not problems, "Check failed:\n  " + "\n  ".join(problems))

    # install and rollback

    def known_good(self):
        """Commits that passed here and still match their own checksum list."""
        good = {}
        for mark in sorted(self.store.glob("*/" + PASSED)):
            folder = mark.parent
            try:
                release = read_list(folder / LIST, folder.name)
                good[release.commit] = release, release.load(folder)
            except (ReleaseError, OSError, ValueError) as error:
                print(f"Ignoring {folder}: {error}")
        return good

    def keep_limits(self, files, without_limits):
        """An older guard ignores limits.json, which would silently lift its throttle cap."""
        if uses_limits(files):
            return
        need(without_limits or not self.limits.exists(),
             f"This version ignores {self.limits}, so your throttle cap would no longer "
             "apply. To continue anyway, add --without-limits and keep Studio's cap low")
        if self.limits.exists() or uses_limits(self.installed()):
            print("WARNING: this version has no throttle cap, no throttle ramp and no "
                  "low-voltage stop. Only Studio's speed setting limits it.")

    def install(self, release, folder, replace_unverified=False, without_limits=False):
        files = release.load(folder)
        self.require_stopped()
        if not self.differences(release):
            self.keep_running()
            print("Already installed. The guard was not changed.")
            return
        known = any(not self.differences(good) for good, _ in self.known_good().values())
        need(known or replace_unverified,
             "The installed guard has not passed the five-stop test here, so there would be "
             "no way back to it. Test it first. To replace it anyway, add --replace-unverified")
        self.keep_limits(files, without_limits)
        self.put(release, files)
        self.keep_running()
        print(f"Installed {release.commit}. The guard is stopped.")

    def rollback(self, commit, without_limits=False):
        good = self.known_good()
        matches = [found for found in good if len(commit) >= 7 and found.startswith(commit)]
        need(len(matches) == 1, f"{commit} is not a known good version. "
                                f"Known good: {', '.join(good) or 'none'}")
        release, files = good[matches[0]]
        self.require_stopped()
        if not self.differences(release):
            self.keep_running()
            print("Already installed. The guard was not changed.")
            return
        self.keep_limits(files, without_limits)
        self.put(release, files)
        self.keep_running()
        print(f"Rolled back to {release.commit}. The guard is stopped.")

    def put(self, release, files):
        """Swap in the whole guard. Any failure restores exactly what was there."""
        new, old = (self.code.with_name("pi_guard" + end) for end in (".new", ".old"))
        need(not old.exists(), f"{old} was left by an interrupted install. Compare it with "
                               f"{self.code}, then move it away")
        if new.exists():
            shutil.rmtree(new)
        unit = files[UNIT]
        old_unit = self.unit.read_bytes() if self.unit.exists() else None
        write_tree(new, {name.removeprefix("pi_guard/"): data for name, data in files.items()
                         if name != UNIT})
        for folder in (new, *(path for path in new.rglob("*") if path.is_dir())):
            folder.chmod(0o755)
        had_code = self.code.exists()
        self.store.mkdir(parents=True, exist_ok=True)
        self.store.chmod(0o700)
        backup = Path(tempfile.mkdtemp(prefix="replaced-", dir=self.store))
        if had_code:
            shutil.copytree(self.code, backup / "pi_guard")
        if old_unit is not None:
            write_tree(backup, {UNIT: old_unit})
        flush_tree(new)
        flush_tree(backup)
        flush(self.store)
        print("Copy of the replaced files:", backup)
        self.require_stopped()
        # A lost SSH session or Ctrl-C must not land between the two renames.
        numbers = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)
        handlers = {number: signal.signal(number, signal.SIG_IGN) for number in numbers}
        try:
            try:
                if had_code:
                    self.code.rename(old)
                new.rename(self.code)
                flush(self.code.parent)
                self.put_unit(unit)
                problems = self.differences(release)
                need(not problems, "\n  ".join(problems))
            except BaseException:
                if old.exists():
                    if self.code.exists():
                        self.code.rename(new)
                    old.rename(self.code)
                elif not had_code and self.code.exists():
                    self.code.rename(new)
                flush(self.code.parent)
                self.put_unit(old_unit)
                print("Failed. The previous files are back in place.")
                raise
            if had_code:
                shutil.rmtree(old)
        finally:
            for number, handler in handlers.items():
                signal.signal(number, handler)

    def put_unit(self, data):
        if data is None:
            self.unit.unlink(missing_ok=True)
            flush(self.system)
        elif not self.unit.exists() or self.unit.read_bytes() != data:
            temp = self.unit.with_name(GUARD + ".new")
            try:
                temp.write_bytes(data)
                temp.chmod(0o644)
                flush(temp)
                temp.replace(self.unit)
                flush(self.system)
            finally:
                temp.unlink(missing_ok=True)
        else:
            return
        output("systemctl", "daemon-reload")

    # test

    def start(self):
        self.require_stopped()
        self.require_latched()
        output("systemctl", "start", GUARD)
        state = self.show()
        pid, invocation = state["MainPID"], state["InvocationID"]
        need(pid != "0" and invocation, "The guard did not start")
        for _ in range(30):
            time.sleep(1)
            need(self.show()["MainPID"] == pid, "The guard exited while starting")
            listening = f"pid={pid}," in output("ss", "-Hltnp", "sport = :9443")
            if listening and STARTED in self.journal(invocation):
                break
        else:
            raise ReleaseError("The guard did not report a verified start within 30 s")
        self.one_writer(pid)
        self.require_latched()
        return pid, invocation

    def clients(self):
        return len(output("ss", "-Htn", "state", "established",
                          "sport = :9443").splitlines())

    def stop(self, invocation):
        begin = time.monotonic()
        try:
            output("systemctl", "stop", GUARD)
        except subprocess.SubprocessError as error:
            raise UncleanStop(f"The stop command failed: {error}") from error
        seconds = round(time.monotonic() - begin, 2)
        state = self.show()
        for _ in range(5):  # The journal can lag slightly behind the exit.
            log = [line for line in self.journal(invocation) if "Shutdown" in line]
            if STOPPED in log:
                break
            time.sleep(1)
        print(*("  " + line for line in log), sep="\n")
        if (state["ActiveState"], state["Result"]) != ("inactive", "success"):
            raise UncleanStop(f"The guard ended {state['ActiveState']}, {state['Result']}")
        if STOPPED not in log:
            raise UncleanStop("The guard did not confirm that it disarmed")
        if seconds > STOP_LIMIT:
            raise UncleanStop(f"The stop took {seconds} s. The limit is {STOP_LIMIT} s")
        return seconds, log

    def test(self, release):
        problems = self.differences(release)
        need(not problems, "The installed guard is not this release:\n  "
                           + "\n  ".join(problems))
        cycles = []
        try:
            for cycle in range(1, CYCLES + 1):
                print(f"Stop {cycle}/{CYCLES}")
                pid, invocation = self.start()
                for _ in range(60):
                    if self.clients():
                        break
                    time.sleep(1)
                time.sleep(5)
                clients = self.clients()
                need(clients, "Studio is not connected. Open it in live mode and repeat the "
                              "test. The old fault only appeared with a client connected")
                need(self.show()["MainPID"] == pid, "The guard restarted by itself")
                seconds, log = self.stop(invocation)
                self.require_stopped()
                self.require_latched()
                cycles.append(dict(seconds=seconds, clients=clients, log=log))
                print(f"PASS {cycle}/{CYCLES}: {seconds} s, {clients} connected")
            self.start()
        except UncleanStop:
            (self.store / release.commit / PASSED).unlink(missing_ok=True)
            raise
        self.record(release, cycles)
        print(f"PASS: {CYCLES} clean stops. {release.commit} is now known good.")
        print("The guard is running with the software stop latched.")

    def record(self, release, cycles):
        problems = self.differences(release)
        need(not problems, "The guard files changed during the test:\n  "
                           + "\n  ".join(problems))
        folder = self.store / release.commit
        if not folder.exists():
            self.store.mkdir(parents=True, exist_ok=True)
            self.store.chmod(0o700)
            temp = Path(tempfile.mkdtemp(prefix="saving-", dir=self.store))
            write_tree(temp, self.installed())
            (temp / LIST).write_text(release.text)
            flush_tree(temp)
            temp.rename(folder)
            flush(self.store)
        need(read_list(folder / LIST, release.commit).sums == release.sums,
             f"{folder} holds a different checksum list. Inspect it")
        release.load(folder)
        temp = folder / (PASSED + ".new")
        temp.write_text(json.dumps(dict(
            commit=release.commit, cycles=cycles,
            finished=datetime.datetime.now().astimezone().isoformat(timespec="seconds"),
        ), indent=1) + "\n")
        flush(temp)
        temp.replace(folder / PASSED)
        flush(folder)
        print("Results:", folder / PASSED)


def main(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest="command", required=True)
    for name, text in (
            ("release", "make a release folder from a commit"),
            ("check", "compare the Pi with a release, changing nothing"),
            ("test", "stop and start the installed guard five times"),
            ("install", "replace the stopped guard"),
            ("rollback", "restore a version that passed the test here")):
        command = commands.add_parser(name, help=text)
        command.add_argument("commit")
        if name == "release":
            command.add_argument("folder", type=Path)
        elif name != "rollback":
            command.add_argument("list", type=Path, help="the release's SHA256SUMS")
        if name == "install":
            command.add_argument("--replace-unverified", action="store_true",
                                 help="replace a guard that never passed the test here")
        if name in ("install", "rollback"):
            command.add_argument("--without-limits", action="store_true",
                                 help="accept a version that ignores limits.json")
    args = parser.parse_args(argv)
    try:
        if args.command == "release":
            commit = make_release(Path(__file__).resolve().parent.parent,
                                  args.commit, args.folder)
            print(f"Release {commit} is in {args.folder}")
            return
        need(os.uname().nodename == "sparxpi", "Run this on the Pi 3 (sparxpi)")
        need(os.geteuid() == 0, "Run this with sudo")
        os.umask(0o022)
        pi = Pi()
        with open(pi.lock, "w") as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                raise ReleaseError("Another guard release command is running") from None
            if args.command == "rollback":
                pi.rollback(args.commit, args.without_limits)
                return
            release = read_list(args.list, args.commit)
            if args.command == "install":
                pi.install(release, args.list.resolve().parent, args.replace_unverified,
                           args.without_limits)
            else:
                getattr(pi, args.command)(release)
    except (ReleaseError, OSError, subprocess.SubprocessError) as error:
        raise SystemExit(f"STOP: {error}") from None


if __name__ == "__main__":
    main()
