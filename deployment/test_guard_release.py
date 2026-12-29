"""Run the guard release script in temporary folders with fake system commands."""
import contextlib
import io
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import guard_release as gr

REPO = Path(__file__).resolve().parent.parent

# One program stands in for every system command. It models a guard that logs
# its start and stop, and it records each command so tests can check the order.
FAKE = """#!%s -IS
import json, os, sys
from pathlib import Path
path = Path(os.environ["FAKE"]) / "state"
s = json.loads(path.read_text())
name, args = Path(sys.argv[0]).name, sys.argv[1:]
s["calls"].append(" ".join([name, *args]))
code = 0
if name == "systemctl":
    verb = [a for a in args if not a.startswith("--")][0]
    if verb in s["fail"]:
        code = 1
    elif verb == "start":
        s["starts"] += 1
        s["pid"], s["state"], s["result"] = 100 + s["starts"], "active", "success"
        s["log"] = [s["started"]]
        if s["starts"] >= s["from_start"]:
            s.update(s["on_start"])
    elif verb == "stop":
        s["pid"], s["state"], s["result"] = 0, s["ends"], s["end_result"]
        s["log"] += ["Shutdown 1/3 ARM 4 0: OK", s["stopped"]]
        s.update(s["on_stop"])
    elif verb == "show" and args[-1] == "sparx-base.service":
        print("LoadState=masked\\nActiveState=" + s["base"] + "\\nMainPID=0")
    elif verb == "show":
        print("LoadState=loaded\\nActiveState=%%s\\nMainPID=%%s\\nResult=%%s" %% (
            s["state"], s["pid"], s["result"]))
        print("InvocationID=%%s\\nDropInPaths=\\nNeedDaemonReload=%%s" %% (
            s["starts"], s["reload"]))
        print("UnitFileState=" + s["boot"])
        if s["exits"]:
            s["pid"] = 0
elif name == "journalctl":
    print("\\n".join(s["log"]))
elif name == "ss" and "-Hltnp" in args:
    s["listening"] and print('LISTEN 0 100 0.0.0.0:9443 0.0.0.0:* users:(("python3",pid=%%s,fd=9))' %% s["pid"])
elif name == "ss":
    print("0 0 192.0.2.1:9443 192.0.2.2:5000\\n" * s["clients"][0], end="")
    if len(s["clients"]) > 1:
        s["clients"].pop(0)
    s["pid"] += s["restarts"]
elif name == "fuser":
    pids = [str(p) for p in ([s["pid"]] if s["pid"] else []) + s["others"]]
    print(" ".join(pids), end="")
    code = 0 if pids else 1
for target, text in s["writes"].items():
    Path(target).write_text(text)
s["writes"] = {}
path.write_text(json.dumps(s))
sys.exit(code)
""" % sys.executable


def quiet(function, *args, **kwargs):
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        function(*args, **kwargs)
    return out.getvalue()


def git(repo, *args):
    return subprocess.run(
        ["git", "-C", repo, "-c", "user.name=t", "-c", "user.email=t@example.invalid",
         "-c", "commit.gpgsign=false", *args],
        check=True, capture_output=True, text=True).stdout.strip()


class Base(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.repo = self.tmp / "repo"
        (self.repo / "pi_guard").mkdir(parents=True)
        (self.repo / "deployment").mkdir()
        git(self.repo, "init", "-q")
        (self.repo / "pi_guard/__init__.py").write_text("")
        self.old = self.commit("old")
        # A later version may add files and change the service file.
        (self.repo / "pi_guard/voltage.py").write_text("LIMIT = 1\n")
        self.new = self.commit("new")

    def commit(self, text):
        (self.repo / "pi_guard/service.py").write_text(f"VERSION = {text!r}\n")
        (self.repo / gr.UNIT).write_text(f"# {text}\n")
        git(self.repo, "add", "-A")
        git(self.repo, "commit", "-qm", text)
        folder = self.tmp / text
        commit = gr.make_release(self.repo, "HEAD", folder)
        return SimpleNamespace(commit=commit, folder=folder, list=folder / gr.LIST,
                               release=gr.read_list(folder / gr.LIST, commit))


class Making(Base):
    def test_uses_the_commit_and_standard_checksums(self):
        (self.repo / "pi_guard/service.py").write_text("uncommitted\n")
        gr.make_release(self.repo, self.old.commit[:10], self.tmp / "again")
        self.assertEqual((self.tmp / "again" / gr.LIST).read_text(), self.old.release.text)
        self.assertNotIn("pi_guard/voltage.py", self.old.release.sums)
        self.assertIn("pi_guard/voltage.py", self.new.release.sums)
        subprocess.run(["sha256sum", "--strict", "-c", gr.LIST], cwd=self.tmp / "again",
                       check=True, capture_output=True)
        for name in gr.TOOLS:
            self.assertEqual((self.tmp / "again/deployment" / name).read_bytes(),
                             (REPO / "deployment" / name).read_bytes())

    def test_bad_lists_are_refused(self):
        text = self.new.release.text
        for changed, message in (
                (text.replace("# commit ", "# "), "does not name"),
                (text.replace("voltage.py", "../voltage.py"), "Unexpected file"),
                (text.replace("pi_guard/voltage.py", "/etc/passwd"), "Unexpected file"),
                (text + text.splitlines()[-1], "listed twice"),
                (text + "junk\n", "Unreadable"),
                ("\n".join(text.splitlines()[:2]), "incomplete")):
            with self.subTest(message), self.assertRaisesRegex(gr.ReleaseError, message):
                gr.Release(changed, self.new.commit)
        for commit in (self.old.commit, self.new.commit[:6], ""):
            with self.assertRaisesRegex(gr.ReleaseError, "list is for commit"):
                gr.Release(text, commit)

    def test_this_repository_can_be_released(self):
        """No checksum is stored in Git, so a guard change needs no edit here."""
        commit = gr.make_release(REPO, "HEAD", self.tmp / "real")
        sums = gr.read_list(self.tmp / "real" / gr.LIST, commit).sums
        self.assertLessEqual({"pi_guard/guard.py", "pi_guard/transport.py"}, set(sums))
        code = "".join(path.read_text() for path in (REPO / "pi_guard").glob("*.py"))
        for text in (gr.STARTED, gr.STOPPED, gr.TTY):
            self.assertIn(text, code)
        # The rollback warning recognises a guard with limits by this name.
        if (REPO / "deployment/guard-limits.example.json").exists():
            self.assertIn("limits.json", (REPO / "pi_guard/service.py").read_text())
        # The Pi has only this folder, so its tools must import from it alone.
        for tool in ("guard_preflight", "check_esp_watchdog"):
            subprocess.run([sys.executable, "-B", "-c", f"import deployment.{tool} as tool; "
                            f"assert tool.__file__.startswith({str(self.tmp)!r})"],
                           cwd=self.tmp / "real", check=True)

    def test_versions_with_the_stale_reply_fault_are_refused(self):
        for commit in gr.FAULTY.values():
            if subprocess.run(["git", "-C", REPO, "cat-file", "-e", commit + "^{commit}"],
                              capture_output=True).returncode:
                self.skipTest("Needs the full Git history")
            with self.assertRaisesRegex(gr.ReleaseError, "stale-reply fault"):
                gr.make_release(REPO, commit, self.tmp / commit)
            self.assertFalse((self.tmp / commit).exists())


class OnPi(Base):
    def setUp(self):
        super().setUp()
        root = self.root = self.tmp / "root"
        self.pi = gr.Pi(root)
        for folder in (self.pi.system, self.pi.code.parent, self.pi.latch.parent,
                       self.pi.tty.parent, self.pi.lock.parent, self.tmp / "bin"):
            folder.mkdir(parents=True)
        shutil.copytree(self.old.folder / "pi_guard", self.pi.code)
        shutil.copy(self.old.folder / gr.UNIT, self.pi.unit)
        (self.pi.system / gr.LEGACY).symlink_to("/dev/null")
        self.latch(True)
        master, slave = os.openpty()  # A real character device.
        self.addCleanup(os.close, master)
        self.addCleanup(os.close, slave)
        os.chmod(os.ttyname(slave), 0o600)
        self.pi.tty.symlink_to(os.ttyname(slave))
        for name in ("systemctl", "journalctl", "ss", "fuser"):
            path = self.tmp / "bin" / name
            path.write_text(FAKE)
            path.chmod(0o755)
        self.set(calls=[], fail=[], starts=0, pid=0, state="inactive", result="success",
                 base="inactive", ends="inactive", end_result="success", log=[],
                 started=gr.STARTED, stopped=gr.STOPPED, clients=[1], others=[],
                 boot="enabled", reload="no", listening=True, exits=False, restarts=0,
                 from_start=1, on_start={}, on_stop={}, writes={})
        account = SimpleNamespace(pw_name="sparx-guard", gr_name="sparx-guard")
        for patcher in (
                patch.dict(os.environ, FAKE=str(self.tmp),
                           PATH=f"{self.tmp / 'bin'}:{os.environ['PATH']}"),
                patch.object(gr, "OWNER", os.getuid()), patch.object(gr.time, "sleep"),
                patch("pwd.getpwuid", return_value=account),
                patch("grp.getgrgid", return_value=account)):
            self.enterContext(patcher)

    def get(self):
        return json.loads((self.tmp / "state").read_text())

    def set(self, **changes):
        path = self.tmp / "state"
        state = json.loads(path.read_text()) if path.exists() else {}
        path.write_text(json.dumps({**state, **changes}))

    def latch(self, stop):
        self.pi.latch.write_text(json.dumps(
            dict(stop=stop, require_arming_after_boot=True, boot="")))

    def snapshot(self):
        return {str(path): (path.read_bytes(), path.stat().st_mode)
                for folder in (self.pi.code.parent, self.pi.system)
                for path in folder.rglob("*") if path.is_file()}

    def assert_installed(self, version):
        self.assertEqual(self.pi.differences(version.release), [])
        self.assertEqual(sorted(path.name for path in self.pi.code.parent.iterdir()),
                         ["pi_guard"])

    def pass_test(self):
        with patch.object(gr, "CYCLES", 1):
            quiet(self.pi.test, self.old.release)
        self.set(pid=0, state="inactive")

    def refused(self, message, function, *args, **kwargs):
        before = self.snapshot()
        with self.assertRaisesRegex(gr.ReleaseError, message):
            quiet(function, *args, **kwargs)
        self.assertEqual(self.snapshot(), before)

    def install(self, version, **kwargs):
        return quiet(self.pi.install, version.release, version.folder, **kwargs)

    def test_five_stops_then_install_then_rollback(self):
        result = quiet(self.pi.test, self.old.release)
        self.assertIn("PASS 5/5", result)
        state = self.get()
        self.assertEqual((state["starts"], state["state"]), (6, "active"))
        self.assertEqual(sum(call.startswith("systemctl stop") for call in state["calls"]), 5)
        saved = json.loads((self.pi.store / self.old.commit / gr.PASSED).read_text())
        self.assertEqual(len(saved["cycles"]), 5)
        self.assertIn(gr.STOPPED, saved["cycles"][0]["log"])

        self.refused("Stop the guard first", self.pi.install, self.new.release,
                     self.new.folder)
        self.set(pid=0, state="inactive", calls=[])
        self.install(self.new)
        self.assert_installed(self.new)
        self.assertIn("Already installed", self.install(self.new))
        # The new version has not passed, so it is not a rollback target.
        self.refused("not a known good", self.pi.rollback, self.new.commit)
        quiet(self.pi.rollback, self.old.commit[:7])
        self.assert_installed(self.old)
        calls = self.get()["calls"]
        self.assertEqual(calls.count("systemctl daemon-reload"), 2)
        self.assertFalse([call for call in calls if call.startswith((
            "systemctl start", "systemctl stop", "systemctl enable"))])

    def test_unverified_guard_needs_the_flag_and_is_copied(self):
        self.refused("--replace-unverified", self.pi.install, self.new.release,
                     self.new.folder)
        before = (self.pi.code / "service.py").read_bytes()
        self.install(self.new, replace_unverified=True)
        self.assert_installed(self.new)
        copy, = self.pi.store.glob("replaced-*")
        self.assertEqual((copy / "pi_guard/service.py").read_bytes(), before)
        self.refused("not a known good", self.pi.rollback, self.old.commit)

    def test_altered_release_or_backup_is_refused(self):
        with (self.new.folder / "pi_guard/service.py").open("a") as file:
            file.write("# altered\n")
        self.refused("does not match", self.pi.install, self.new.release, self.new.folder)
        self.pass_test()
        with (self.pi.store / self.old.commit / "pi_guard/service.py").open("a") as file:
            file.write("# altered\n")
        self.refused("not a known good", self.pi.rollback, self.old.commit)

    def test_every_failing_swap_step_restores_everything(self):
        before = self.snapshot()
        rename, replace = Path.rename, Path.replace

        def failing(original, name):
            def move(path, target):
                if path.name == name and not failed:
                    failed.append(name)
                    raise OSError("simulated")
                return original(path, target)
            return move
        for name in ("pi_guard", "pi_guard.new", gr.GUARD + ".new"):
            failed = []
            with self.subTest(name), patch.object(Path, "rename", failing(rename, name)), \
                    patch.object(Path, "replace", failing(replace, name)), \
                    self.assertRaisesRegex(OSError, "simulated"):
                self.install(self.new, replace_unverified=True)
            self.assertEqual(failed, [name])
            shutil.rmtree(self.pi.code.with_name("pi_guard.new"))
            self.assertEqual(self.snapshot(), before)
        with patch.object(self.pi, "differences", return_value=["bad copy"]):
            with self.assertRaisesRegex(gr.ReleaseError, "bad copy"):
                self.install(self.new, replace_unverified=True)
        shutil.rmtree(self.pi.code.with_name("pi_guard.new"))
        self.assertEqual(self.snapshot(), before)

    def test_hangup_during_the_swap_does_not_interrupt_it(self):
        original, handler = Path.rename, signal.getsignal(signal.SIGHUP)

        def rename(path, target):
            os.kill(os.getpid(), signal.SIGHUP)
            return original(path, target)
        with patch.object(Path, "rename", rename):
            self.install(self.new, replace_unverified=True)
        self.assert_installed(self.new)
        self.assertEqual(signal.getsignal(signal.SIGHUP), handler)

    def test_interrupted_install_can_be_seen_and_rolled_back(self):
        self.pass_test()
        old = self.pi.code.with_name("pi_guard.old")
        self.pi.code.rename(old)
        self.refused("is missing", self.pi.check, self.old.release)
        self.refused("interrupted install", self.pi.rollback, self.old.commit)
        old.rename(self.tmp / "moved")
        quiet(self.pi.rollback, self.old.commit)
        self.assert_installed(self.old)

    def test_second_motor_program_blocks_everything(self):
        mask = self.pi.system / gr.LEGACY

        def unmask():
            mask.unlink()
            mask.write_text("unit\n")
        for change, message in (
                (lambda: self.set(others=[77]), "serial port open: .*77"),
                (lambda: self.set(others=[], base="active"), "masked and inactive"),
                (lambda: (self.set(base="inactive"), os.chmod(self.pi.tty, 0o660)), "0660"),
                (lambda: (os.chmod(self.pi.tty, 0o600), unmask()), "not masked")):
            change()
            with self.subTest(message):
                self.refused(message, self.pi.install, self.new.release, self.new.folder,
                             replace_unverified=True)
                self.refused(message, self.pi.test, self.old.release)
                self.refused(message, self.pi.check, self.old.release)
        self.assertEqual(self.get()["starts"], 0)

    def test_unclean_stops_fail_and_withdraw_known_good(self):
        mark = self.pi.store / self.old.commit / gr.PASSED
        for change, message in (
                (dict(stopped="Shutdown: disarm unconfirmed"), "did not confirm"),
                (dict(ends="failed", end_result="timeout"), "ended failed, timeout"),
                (dict(fail=["stop"]), "stop command failed"),
                (None, "limit is -1 s")):
            with self.subTest(message), patch.object(gr, "CYCLES", 1):
                quiet(self.pi.test, self.old.release)
                self.assertTrue(mark.exists())
                limit = gr.STOP_LIMIT if change else -1
                self.set(pid=0, state="inactive", starts=0, **(change or {}))
                with patch.object(gr, "STOP_LIMIT", limit):
                    self.refused(message, self.pi.test, self.old.release)
                self.assertEqual(self.get()["starts"], 1)
                self.assertFalse(mark.exists())
                self.set(pid=0, state="inactive", ends="inactive", end_result="success",
                         stopped=gr.STOPPED, fail=[])

    def test_test_needs_studio_latch_start_and_matching_files(self):
        self.refused("not this release", self.pi.test, self.new.release)
        self.latch(False)
        self.refused("Press Software stop", self.pi.test, self.old.release)
        self.latch(True)
        self.assertEqual(self.get()["starts"], 0)
        self.set(clients=[0])
        self.refused("Studio is not connected", self.pi.test, self.old.release)
        self.set(clients=[1], pid=0, state="inactive", started="waiting")
        self.refused("verified start", self.pi.test, self.old.release)
        self.assertFalse(self.pi.store.exists())

    def test_any_fault_during_the_five_stops_fails_the_test(self):
        unlatched = {str(self.pi.latch): self.pi.latch.read_text().replace("true", "false", 1)}
        faults = (
            (dict(on_start=dict(pid=0)), "did not start"),
            (dict(on_start=dict(exits=True)), "exited while starting"),
            (dict(listening=False), "verified start"),
            (dict(on_start=dict(others=[77])), "serial port open: .*77"),
            (dict(on_start=dict(writes=unlatched)), "Press Software stop"),
            (dict(clients=[1, 0]), "Studio is not connected"),
            (dict(restarts=1), "restarted by itself"),
            (dict(on_stop=dict(others=[77])), "serial port open: .*77"),
            (dict(on_stop=dict(writes=unlatched)), "Press Software stop"),
            (dict(from_start=2, on_start=dict(pid=0)), "did not start"),
            (dict(on_stop=dict(writes={str(self.pi.code / "service.py"): "changed = 1\n"})),
             "changed during the test"),
        )
        normal = self.get()
        code = (self.pi.code / "service.py").read_text()
        for fault, message in faults:
            expected = (["start", "stop"] if "on_stop" in fault else
                        ["start", "stop", "start"] if "from_start" in fault else ["start"])
            if "changed" in message:
                expected.append("start")
            with self.subTest(fault), patch.object(gr, "CYCLES", 1):
                self.set(**{**normal, **fault})
                self.latch(True)
                with self.assertRaisesRegex(gr.ReleaseError, message):
                    quiet(self.pi.test, self.old.release)
                self.assertFalse(list(self.pi.store.glob("*/" + gr.PASSED)))
                # It must stop at once, before another start or stop.
                calls = [call.split()[1] for call in self.get()["calls"]
                         if call.startswith(("systemctl start", "systemctl stop"))]
                self.assertEqual(calls, expected)
                (self.pi.code / "service.py").write_text(code)

    def test_files_are_on_disk_before_they_are_used(self):
        """Losing power after an install must not leave empty files."""
        events, fsync = [], os.fsync
        rename, replace = Path.rename, Path.replace

        def sync(handle):
            events.append(os.readlink(f"/proc/self/fd/{handle}"))
            fsync(handle)

        def move(original):
            def moved(path, target):
                for item in (*path.rglob("*"), path):
                    self.assertIn(str(item), events, f"{item} was not flushed")
                original(path, target)
                events.append("moved " + str(target))
            return moved
        with patch.object(os, "fsync", sync), patch.object(Path, "replace", move(replace)), \
                patch.object(Path, "rename", move(rename)):
            self.pass_test()
            # The old folder is already installed, so only its new name needs flushing.
            events.extend(map(str, (self.pi.code, *self.pi.code.rglob("*"))))
            self.install(self.new)
        for target, folder in ((self.pi.code, self.pi.code.parent),
                               (self.pi.unit, self.pi.system),
                               (self.pi.store / self.old.commit, self.pi.store),
                               (self.pi.store / self.old.commit / gr.PASSED,
                                self.pi.store / self.old.commit)):
            after = events[events.index("moved " + str(target)):]
            self.assertIn(str(folder), after)
        copy, = self.pi.store.glob("replaced-*")
        for path in copy.rglob("*"):
            self.assertIn(str(path), events)

    def test_losing_the_throttle_cap_needs_the_flag(self):
        limits = self.commit("limits.json")
        self.pass_test()
        self.install(limits)
        # Without a limits file there is no chosen cap to lose, but still say so.
        self.assertIn("WARNING", quiet(self.pi.rollback, self.old.commit))
        self.install(limits)
        self.pi.limits.parent.mkdir()
        self.pi.limits.write_text("{}")
        self.refused("--without-limits", self.pi.rollback, self.old.commit)
        self.refused("--without-limits", self.pi.install, self.new.release, self.new.folder,
                     replace_unverified=True)
        self.assertIn("WARNING", quiet(self.pi.rollback, self.old.commit, True))
        self.assert_installed(self.old)
        self.assertNotIn("WARNING", self.install(limits))

    def test_check_needs_a_running_guard_that_starts_at_boot(self):
        running = dict(pid=50, state="active", boot="enabled", reload="no")
        for change, message in (
                (dict(pid=0, state="failed"), "not running. It is failed"),
                (dict(pid=0, state="inactive"), "not running. It is inactive"),
                (dict(boot="disabled"), "does not start at boot"),
                (dict(reload="yes"), "has not loaded")):
            self.set(**{**running, **change})
            with self.subTest(message):
                self.refused(message, self.pi.check, self.old.release)
        self.set(**running)
        self.assertEqual(quiet(self.pi.check, self.old.release).count("PASS"), 3)

    def test_updates_are_told_to_leave_the_guard_running(self):
        self.set(pid=50, state="active")
        quiet(self.pi.check, self.old.release)  # No needrestart, nothing to require.
        self.pi.needrestart.parent.mkdir(parents=True)
        self.refused("Automatic updates can restart", self.pi.check, self.old.release)
        self.set(pid=0, state="inactive")
        self.assertIn("wrote", quiet(self.pi.install, self.old.release, self.old.folder))
        self.assertEqual(self.pi.needrestart.read_text(), gr.NEEDRESTART)
        self.assertNotIn("wrote", quiet(self.pi.install, self.old.release, self.old.folder))
        self.set(pid=50, state="active")
        self.assertEqual(quiet(self.pi.check, self.old.release).count("PASS"), 3)
        self.pi.needrestart.write_text("# edited\n")
        self.refused("Automatic updates can restart", self.pi.check, self.old.release)
        # Rollback repairs it too, even with nothing else to roll back.
        self.set(pid=0, state="inactive")
        self.pass_test()
        self.pi.needrestart.write_text("# edited\n")
        self.assertIn("wrote", quiet(self.pi.rollback, self.old.commit))
        self.assertEqual(self.pi.needrestart.read_text(), gr.NEEDRESTART)

    def test_the_needrestart_override_matches_only_the_guard(self):
        script = ("my %nrconf; eval $ARGV[0]; die $@ if $@; my @k = keys %{$nrconf{override_rc}};"
                  "for my $u (@ARGV[1..$#ARGV]) { print((grep { $u =~ /$_/ } @k) ? 1 : 0) }")
        units = [gr.GUARD, "sparx-guard-firewall.service", "sparx-health.service"]
        result = subprocess.run(["perl", "-e", script, gr.NEEDRESTART, *units], check=True,
                                capture_output=True, text=True)
        self.assertEqual(result.stdout, "100")

    def test_check_reports_every_difference(self):
        self.set(pid=50, state="active")
        (self.pi.code / "extra.py").write_text("")
        (self.pi.code / "service.py").chmod(0o666)
        self.pi.code.chmod(0o777)
        self.pi.unit.write_text("edited\n")
        self.refused("(?s)sparx-guard.service differs.*extra.py is not part.*"
                     "service.py must be writable only by root.*pi_guard must be writable",
                     self.pi.check, self.old.release)

    def test_command_line(self):
        host = SimpleNamespace(nodename="sparxpi")
        real = gr.Pi
        with patch.object(gr, "Pi", lambda: real(self.root)), \
                patch.object(gr.os, "umask"), patch.object(gr.os, "geteuid", return_value=0):
            with self.assertRaisesRegex(SystemExit, "Run this on the Pi 3"):
                gr.main(["rollback", self.old.commit])
            with patch.object(gr.os, "uname", return_value=host):
                self.assertIn("known good", quiet(
                    gr.main, ["test", self.old.commit, str(self.old.list)]))
                self.set(pid=0, state="inactive")
                quiet(gr.main, ["install", self.new.commit, str(self.new.list)])
                self.assert_installed(self.new)
                self.set(pid=50, state="active")
                quiet(gr.main, ["check", self.new.commit, str(self.new.list)])
                self.set(pid=0, state="inactive")
                with self.assertRaisesRegex(SystemExit, "STOP: .*not a known good"):
                    gr.main(["rollback", self.new.commit])
                quiet(gr.main, ["rollback", self.old.commit])
                self.assert_installed(self.old)


del Base  # Shared setup only.

if __name__ == "__main__":
    unittest.main()
