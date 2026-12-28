"""Run the installer in a temporary root with fake sudo and systemctl commands."""
import contextlib
import io
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

import install

# Every changing command runs through this so that a test can make it fail.
STEP = r"""#!/bin/bash
echo "$*" >> "$FAKE/log"
if [ -s "$FAKE/fail" ] && [[ "$*" =~ $(cat "$FAKE/fail") ]]; then
    [ -e "$FAKE/fail-always" ] || : > "$FAKE/fail"
    [ -e "$FAKE/kill" ] && "$@" && kill -"$(cat "$FAKE/kill")" "$PPID" && exit
    echo "simulated failure: $*" >&2
    exit 1
fi
exec "$@"
"""

# A closed terminal: sudo cannot ask for a password.
SUDO = """#!/bin/bash
echo "sudo: a password is required" >&2
exit 1
"""

# Models the parts of systemd that matter here: masks are links to /dev/null.
SYSTEMCTL = """#!%s
import json, os, sys
from pathlib import Path
fake = Path(os.environ["FAKE"])
state = json.loads((fake / "units").read_text())
folder = fake / "root/etc/systemd/system"
args = [a for a in sys.argv[1:] if not a.startswith("--")]
verb, names = args[0], args[1:]

def masked(name):
    return (folder / name).is_symlink()

def unit(name):
    return state.setdefault(name, {"pid": 0, "enabled": False})

for name in names:
    if verb != "show" and (masked(name) or not (folder / name).exists()):
        sys.exit("cannot " + verb + " " + name)
    if verb == "restart":
        state["next"] += 1
        unit(name)["pid"] = state["next"]
    elif verb == "stop":
        unit(name)["pid"] = 0
    elif verb in ("enable", "disable"):
        unit(name)["enabled"] = verb == "enable"
    elif verb == "show":
        item = state.get(name, {"pid": 0, "enabled": False})
        exists = masked(name) or (folder / name).exists()
        if name in state["crashing"] and item["pid"]:
            state["next"] += 1
            item["pid"] = state["next"]
        print("LoadState=" + ("masked" if masked(name) else "loaded" if exists else "not-found"))
        print("ActiveState=" + ("active" if item["pid"] else "inactive"))
        print("SubState=" + ("running" if item["pid"] else "dead"))
        print("UnitFileState=" + ("masked" if masked(name) else "" if not exists else
                                  "enabled" if item["enabled"] else "disabled"))
        print("MainPID=" + str(item["pid"]))
(fake / "units").write_text(json.dumps(state))
""" % sys.executable


class TestInstaller(install.Installer):
    def run(self, *args):
        super().run("step", *args)


class InstallTests(unittest.TestCase):
    hostname = "sparxpi"

    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.fake = Path(temp.name)
        self.root = self.fake / "root"
        self.system = self.root / "etc/systemd/system"
        self.system.mkdir(parents=True)
        (self.fake / "bin").mkdir()
        for name, text in (("step", STEP), ("sudo", SUDO),
                           ("systemctl", SYSTEMCTL)):
            path = self.fake / "bin" / name
            path.write_text(text)
            path.chmod(0o755)
        (self.fake / "log").touch()
        environment = {"FAKE": str(self.fake),
                       "PATH": f"{self.fake / 'bin'}:{os.environ['PATH']}"}
        for patcher in (patch.dict(os.environ, environment),
                        patch("install.time.sleep"),
                        patch("install.SETTLE_SECONDS", 1)):
            patcher.start()
            self.addCleanup(patcher.stop)
        self.setup_host()

    def setup_host(self):
        """A Pi 3 with the guard running and the previous release installed."""
        (self.system / install.LEGACY).symlink_to("/dev/null")
        (self.system / install.GUARD).write_text("guard\n")
        for role in ("description", "health"):
            (self.system / f"sparx-{role}.service").write_text(
                install.unit("sparx", "base description", role))
        opt = self.root / "opt/sparx"
        opt.mkdir(parents=True)
        for name in install.RELEASES:
            (opt / name).write_bytes((install.HERE / name).read_bytes())
        calibration = self.root / "etc/sparx/base.yaml"
        calibration.parent.mkdir()
        calibration.write_text("calibration\n")
        self.units(**{"sparx-guard": (100, True), "sparx-description": (101, True),
                      "sparx-health": (102, True)})

    def units(self, crashing=(), **units):
        (self.fake / "units").write_text(json.dumps({
            "next": 1000, "crashing": crashing,
            **{name + ".service": {"pid": pid, "enabled": enabled}
               for name, (pid, enabled) in units.items()}}))

    def state(self, name):
        return json.loads((self.fake / "units").read_text()).get(name + ".service")

    def fail_step(self, pattern, always=False):
        (self.fake / "fail").write_text(pattern)
        if always:
            (self.fake / "fail-always").touch()

    def log(self):
        return (self.fake / "log").read_text().splitlines()

    def snapshot(self):
        """Installed files, links and modes, leaving out the backups."""
        files = {}
        for path in sorted(self.root.rglob("*")):
            name = str(path.relative_to(self.root))
            if name.startswith("var") or (path.is_dir() and not path.is_symlink()):
                continue
            files[name] = (os.readlink(path) if path.is_symlink() else
                           (path.read_bytes(), path.stat().st_mode))
        return files

    def installer(self, replace=()):
        return TestInstaller(self.hostname, self.root, replace)

    def apply(self, installer=None):
        installer = installer or self.installer()
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(installer.plan(), [])
            installer.apply()
        return installer

    def failed(self, message, installer=None):
        with self.assertRaisesRegex(install.InstallError, message):
            self.apply(installer)

    def assert_boundary(self):
        self.assertEqual(os.readlink(self.system / install.LEGACY), "/dev/null")
        self.assertEqual(self.state("sparx-guard"), {"pid": 100, "enabled": True})
        for line in self.log():
            self.assertNotRegex(line, "sparx-(base|guard)")


class Pi3(InstallTests):
    def test_update_leaves_guard_and_mask_alone(self):
        self.apply()
        self.assert_boundary()
        health = (self.system / "sparx-health.service").read_text()
        self.assertIn('"ROLES=guard description"', health)
        self.assertGreater(self.state("sparx-health")["pid"], 1000)
        self.assertEqual((self.root / "etc/sparx/base.yaml").read_text(), "calibration\n")

    def test_refuses_unless_legacy_is_masked_and_inactive(self):
        mask = self.system / install.LEGACY
        before = self.snapshot()
        mask.unlink()
        self.assertIn("must be inactive and masked", self.installer().plan()[0])
        mask.write_text("unit\n")
        self.assertIn("must be inactive and masked", self.installer().plan()[0])
        mask.unlink()
        mask.symlink_to("/dev/null")
        self.units(**{"sparx-base": (55, False)})
        self.assertIn("must be inactive and masked", self.installer().plan()[0])
        self.assertEqual(self.snapshot(), before)
        self.assertEqual(self.log(), [])

    def test_mask_removed_during_install_rolls_back_before_restart(self):
        original = install.Installer.put

        def put(installer, source, dest):
            original(installer, source, dest)
            if dest.name == "sparx-health.service":
                (self.system / install.LEGACY).unlink()
        with patch.object(install.Installer, "put", put):
            self.failed("ROLLBACK INCOMPLETE")
        self.assertFalse([line for line in self.log() if "restart" in line])
        self.assertEqual(self.state("sparx-description")["pid"], 101)

    def test_backup_matches_previous_files(self):
        before = self.snapshot()
        installer = self.apply()
        for target in installer.changes:
            saved = installer.saved(target.dest)
            self.assertEqual((saved.read_bytes(), saved.stat().st_mode),
                             before[str(target.dest.relative_to(self.root))])
        self.assertIn("replace", (installer.backup / "plan.txt").read_text())

    def test_second_run_has_nothing_to_do(self):
        self.apply()
        installer = self.installer()
        self.assertEqual(installer.plan(), [])
        self.assertTrue(installer.current())

    def test_previous_monitor_release_is_accepted(self):
        monitor = self.root / "opt/sparx/monitor.py"
        monitor.write_text("released earlier\n")
        releases = {**install.RELEASES, "monitor.py": (
            install.digest(monitor.read_bytes()), install.RELEASES["monitor.py"][-1])}
        with patch.object(install, "RELEASES", releases):
            self.apply()
        self.assertEqual(monitor.read_bytes(), (install.HERE / "monitor.py").read_bytes())

    def test_unknown_version_needs_explicit_replace(self):
        monitor = self.root / "opt/sparx/monitor.py"
        monitor.write_text("newer or edited\n")
        problems = self.installer().plan()
        self.assertEqual(len(problems), 1)
        self.assertIn("newer or locally modified", problems[0])
        installer = self.apply(self.installer(["/opt/sparx/monitor.py"]))
        self.assertEqual(installer.saved(monitor).read_text(), "newer or edited\n")

    def test_replace_never_covers_other_files_or_masks(self):
        problems = self.installer(["/etc/systemd/system/" + install.LEGACY]).plan()
        self.assertIn("cannot be replaced", problems[0])
        health = self.system / "sparx-health.service"
        health.unlink()
        health.symlink_to("/dev/null")
        problems = " ".join(self.installer(["/etc/systemd/system/sparx-health.service"]).plan())
        self.assertIn("is a link or special file", problems)
        self.assertIn("is masked", problems)

    def test_altered_checkout_is_refused(self):
        with patch.dict(install.RELEASES, {"monitor.py": ("0" * 64,)}):
            with self.assertRaisesRegex(install.InstallError, "clean checkout"):
                self.installer().plan()

    def test_every_failing_step_restores_everything(self):
        (self.root / "opt/sparx/sparx_power.py").unlink()
        self.units(**{"sparx-guard": (100, True), "sparx-description": (101, True),
                      "sparx-health": (0, False)})
        before = self.snapshot()
        for step in ("cp -a --parents", "cmp",
                     "install .*opt/sparx/sparx_power", "install .*description",
                     "install .*health", "daemon-reload", "systemctl enable",
                     "systemctl restart"):
            with self.subTest(step):
                self.fail_step(step)
                self.failed("Previous files and service states are in place")
                self.assertEqual((self.fake / "fail").read_text(), "")
                self.assertEqual(self.snapshot(), before)
                self.assertEqual(self.state("sparx-health"), {"pid": 0, "enabled": False})
                self.assertGreater(self.state("sparx-description")["pid"], 0)
                self.assert_boundary()

    def test_incomplete_rollback_is_reported(self):
        self.fail_step("systemctl daemon-reload", always=True)
        self.failed("(?s)ROLLBACK INCOMPLETE.*sudo systemctl daemon-reload")
        self.assertIn("base description", (self.system / "sparx-health.service").read_text())

    def test_lost_ssh_session_rolls_back_without_sudo_or_terminal(self):
        before = self.snapshot()
        handler = signal.getsignal(signal.SIGHUP)
        (self.fake / "kill").write_text("HUP")
        self.fail_step("systemctl enable")
        installer = self.installer()
        self.assertEqual(installer.plan(), [])
        with patch("builtins.print", side_effect=OSError("terminal closed")):
            with self.assertRaisesRegex(install.InstallError, "Previous files"):
                installer.apply()
        self.assertEqual(self.snapshot(), before)
        self.assertFalse([line for line in self.log() if "restart" in line])
        self.assertEqual(signal.getsignal(signal.SIGHUP), handler)
        log = (installer.backup / "install.log").read_text()
        self.assertIn("Interrupted by SIGHUP", log)
        self.assertIn("Previous files and service states are in place", log)

    def killed(self, step):
        """Run a whole install in a child that is killed after one step."""
        (self.fake / "kill").write_text("KILL")
        self.fail_step(step)
        pid = os.fork()
        if not pid:
            try:
                self.apply()
            finally:
                os._exit(0)
        self.assertEqual(os.waitstatus_to_exitcode(os.waitpid(pid, 0)[1]), -signal.SIGKILL)

    def test_killed_install_is_finished_by_the_next_run(self):
        # All files are new and the services are running, but on the old code.
        self.killed("systemctl daemon-reload")
        self.assertEqual(self.state("sparx-health")["pid"], 102)
        installer = self.installer()
        self.assertEqual(installer.plan(), [])
        self.assertEqual(installer.changes, [])
        self.assertFalse(installer.current())
        backup = Path(installer.interrupted)
        self.assertIn(str(backup), installer.describe())
        saved = backup / str(self.system / "sparx-health.service").lstrip("/")
        self.assertIn("base description", saved.read_text())
        # A failed second run must not hide the first one.
        (self.fake / "kill").unlink()
        self.fail_step("systemctl restart")
        self.failed("Previous files")
        self.assertEqual(installer.pending.read_text().strip(), str(backup))
        self.apply()
        self.assertGreater(self.state("sparx-health")["pid"], 1000)
        installer = self.installer()
        installer.plan()
        self.assertTrue(installer.current())

    def test_rollback_restarts_only_what_was_running(self):
        self.units(**{"sparx-guard": (100, True), "sparx-description": (0, True),
                      "sparx-health": (102, False)})
        self.fail_step("systemctl restart sparx-description")
        self.failed("Previous files")
        self.assertEqual(self.state("sparx-description"), {"pid": 0, "enabled": True})
        health = self.state("sparx-health")
        self.assertGreater(health["pid"], 1000)
        self.assertFalse(health["enabled"])
        # The restart has to come after the old files are loaded again.
        log = self.log()
        self.assertEqual(log[-2:], ["systemctl daemon-reload",
                                    "systemctl restart sparx-health.service"])

    def test_rollback_stops_services_that_were_stopped(self):
        self.units(crashing=["sparx-description.service"],
                   **{"sparx-guard": (100, True), "sparx-description": (0, False),
                      "sparx-health": (102, True)})
        self.failed("Previous files")
        self.assertEqual(self.state("sparx-description"), {"pid": 0, "enabled": False})
        self.assertGreater(self.state("sparx-health")["pid"], 1000)

    def test_rollback_reports_services_that_do_not_recover(self):
        self.units(crashing=["sparx-health.service"],
                   **{"sparx-guard": (100, True), "sparx-description": (101, True),
                      "sparx-health": (102, True)})
        before = self.snapshot()
        self.failed("(?s)ROLLBACK INCOMPLETE.*sparx-health.service did not stay running")
        self.assertEqual(self.snapshot(), before)
        self.assertTrue(self.installer().pending.exists())
        self.assert_boundary()

    def test_rollback_reports_wrong_enablement(self):
        self.units(**{"sparx-guard": (100, True), "sparx-description": (101, True),
                      "sparx-health": (102, False)})
        original = TestInstaller.run

        def run(installer, *args):
            if args[:2] != ("systemctl", "disable"):
                original(installer, *args)
        self.fail_step("systemctl restart")
        with patch.object(TestInstaller, "run", run):
            self.failed("(?s)ROLLBACK INCOMPLETE.*sparx-health.service is enabled, was disabled")

    def test_install_requires_services_to_be_enabled(self):
        self.units(**{"sparx-guard": (100, True), "sparx-description": (101, True),
                      "sparx-health": (102, False)})
        original = TestInstaller.run

        def run(installer, *args):
            if args[:2] != ("systemctl", "enable"):
                original(installer, *args)
        with patch.object(TestInstaller, "run", run):
            self.failed("Previous files")
        self.assertIn("base description", (self.system / "sparx-health.service").read_text())

    def test_guard_change_during_install_rolls_back(self):
        original = TestInstaller.run

        def run(installer, *args):
            original(installer, *args)
            if args[1:] == ("daemon-reload",) and not installer.rolling_back:
                state = json.loads((self.fake / "units").read_text())
                state["sparx-guard.service"]["pid"] = 200
                (self.fake / "units").write_text(json.dumps(state))
        before = self.snapshot()
        with patch.object(TestInstaller, "run", run):
            self.failed("sparx-guard.service changed during installation")
        self.assertEqual(self.snapshot(), before)
        self.assertFalse([line for line in self.log() if "restart" in line])


class Pi4(InstallTests):
    hostname = "sparxpi4"

    def setup_host(self):
        self.units()

    def test_first_install_and_rollback(self):
        self.fail_step("systemctl restart")
        self.failed("Previous files")
        self.assertEqual(self.snapshot(), {})
        self.apply()
        self.assertEqual({path.name for path in self.system.iterdir()},
                         {"sparx-lidar.service", "sparx-camera.service",
                          "sparx-health.service"})
        self.assertTrue(self.state("sparx-camera")["enabled"])


class CommandLine(InstallTests):
    def run_main(self, *args, user="sparx", uid=1000):
        output = io.StringIO()
        with patch("install.os.uname") as uname, patch("install.pwd.getpwuid") as getpwuid, \
                patch("install.check_ros") as check_ros, contextlib.redirect_stdout(output), \
                patch("install.os.geteuid", return_value=uid), \
                patch("install.os.execvp") as execvp, patch("install.Installer.path",
                      lambda _, name: self.root / str(name).lstrip("/")):
            uname.return_value.nodename = "sparxpi"
            getpwuid.return_value.pw_name = user
            self.check_ros, self.execvp = check_ros, execvp
            install.main(args)
        return output.getvalue()

    def test_dry_run_changes_nothing(self):
        before, units = self.snapshot(), (self.fake / "units").read_text()
        output = self.run_main("--dry-run")
        self.assertIn('-Environment="ROLES=base description"', output)
        self.assertIn('+Environment="ROLES=guard description"', output)
        self.assertIn("untouched sparx-guard.service", output)
        self.assertIn("Dry run passed", output)
        self.check_ros.assert_called_once()
        self.assertEqual(self.snapshot(), before)
        self.assertEqual((self.fake / "units").read_text(), units)
        self.assertEqual(self.log(), [])

    def test_install_then_up_to_date(self):
        self.run_main()
        program, command = self.execvp.call_args.args
        self.assertEqual(program, "sudo")
        self.assertEqual(self.log(), [])
        apply = command[command.index("--apply"):]
        with self.assertRaisesRegex(SystemExit, "without --apply"):
            self.run_main(*apply)
        self.assertIn("Installed", self.run_main(*apply, user="root", uid=0))
        self.assertIn("Already up to date", self.run_main())
        self.assert_boundary()

    def test_root_process_refuses_files_that_changed_after_the_check(self):
        self.run_main("--replace", "/opt/sparx/monitor.py")
        command = self.execvp.call_args.args[1]
        monitor = self.root / "opt/sparx/monitor.py"
        monitor.write_text("edited after the diff was shown\n")
        with self.assertRaisesRegex(SystemExit, "changed since the check"):
            self.run_main(*command[command.index("--apply"):], user="root", uid=0)
        self.assertEqual(monitor.read_text(), "edited after the diff was shown\n")

    def test_wrong_user_and_problems_stop_early(self):
        with self.assertRaisesRegex(SystemExit, "Run as sparx"):
            self.run_main(user="root")
        (self.system / install.LEGACY).unlink()
        with self.assertRaisesRegex(SystemExit, "(?s)Nothing was changed.*GUARD_ROLLOUT"):
            self.run_main()
        self.assertEqual(self.log(), [])


class Release(unittest.TestCase):
    def test_hashes_match_shipped_files(self):
        for name, hashes in install.RELEASES.items():
            data = (install.HERE / name).read_bytes()
            self.assertEqual(install.digest(data), hashes[-1],
                             f"{name} changed. Append its new hash to RELEASES")
        for name in ("monitor.py", "sparx_power.py"):
            compile((install.HERE / name).read_text(), name, "exec")
        subprocess.run(["bash", "-n", install.HERE / "run.sh"], check=True)

    def test_no_host_installs_base_or_guard(self):
        for host in install.HOSTS.values():
            self.assertFalse({"base", "guard"} & set(host.services))


del InstallTests  # Shared setup only.

if __name__ == "__main__":
    unittest.main()
