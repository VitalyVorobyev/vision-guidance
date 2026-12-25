"""Tests of run_gates.py: whatever goes wrong in a gate, the run fails and names the gate."""

import io
import re
import subprocess
import sys
import tempfile
import unittest
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path

from run_gates import COUNTERS, GATES, NOT_IN_WHOLE_STUDY, ROOT, Counts, Gate, main


def python(code: str) -> tuple[str, ...]:
    return (sys.executable, "-c", code)


GOOD = Gate("good", "a", (python("print('fine')"),))
BAD = Gate("bad", "b", (python("print('the reason'); raise SystemExit(101)"),))


class Runs(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name, "repository")
        self.root.mkdir()
        self.git("init", "-q")
        (self.root / "file").write_text("one\n", "utf-8")
        self.git("add", "file")
        self.git("commit", "-q", "-m", "first")

    def git(self, *arguments: str) -> None:
        who = ["-c", "user.name=t", "-c", "user.email=t@example.com", "-c", "commit.gpgsign=false"]
        subprocess.run(["git", "-C", str(self.root), *who, *arguments], check=True)

    def run_gates(self, *gates: Gate, arguments: tuple[str, ...] = ()) -> tuple[int, list[str]]:
        self.logs = self.root.parent / "logs"
        with redirect_stdout(io.StringIO()) as out:
            code = main(arguments, gates, self.root, self.logs)
        return code, out.getvalue().splitlines()

    def test_every_gate_passes(self):
        code, lines = self.run_gates(GOOD)
        self.assertEqual((code, lines[-1]), (0, "all 1 gates passed"))
        self.assertRegex(lines[0], r"^commit  [0-9a-f]{40} \(clean\)$")

    def test_a_step_that_fails_is_named_and_the_others_still_run(self):
        for arguments in [(), ("--serial",)]:
            code, lines = self.run_gates(BAD, GOOD, arguments=arguments)
            self.assertEqual((code, lines[-1]), (1, "FAILED: bad"))
            self.assertIn("the reason", lines)
            self.assertIn("fine", lines)
            self.assertIn("exit code 101", "\n".join(lines))

    def test_a_failed_step_is_not_covered_by_the_next_one(self):
        gate = Gate("two", "a", (*BAD.steps, *GOOD.steps))
        code, lines = self.run_gates(gate)
        self.assertEqual((code, lines[-1]), (1, "FAILED: two"))
        self.assertNotIn("fine", lines)

    def test_every_failed_gate_is_in_the_last_line(self):
        code, lines = self.run_gates(BAD, GOOD, Gate("worse", "b", BAD.steps))
        self.assertEqual((code, lines[-1]), (1, "FAILED: bad, worse"))

    def test_a_program_that_is_missing_or_killed(self):
        for steps, needs in [
            ((("no-such-program",),), ()),
            ((python("import os; os.kill(os.getpid(), 9)"),), ()),
            (GOOD.steps, ("no-such-program",)),
        ]:
            code, lines = self.run_gates(Gate("gate", "a", steps, needs=needs))
            self.assertEqual((code, lines[-1]), (1, "FAILED: gate"))

    def test_a_test_run_without_a_passed_test_or_with_a_hidden_failure(self):
        for printed, expected in [
            ("test result: ok. 3 passed; 0 failed; 1 ignored; 0 measured", 0),
            ("test result: ok. 0 passed; 0 failed; 1 ignored; 0 measured", 1),
            ("test result: FAILED. 3 passed; 1 failed; 1 ignored; 0 measured", 1),
            ("nothing", 1),
        ]:
            gate = Gate("test", "a", (python(f"print({printed!r})"),), tests="cargo")
            self.assertEqual(self.run_gates(gate)[0], expected, printed)

    def test_the_log_is_kept(self):
        self.run_gates(BAD)
        self.assertIn("the reason\n", (self.logs / "bad.log").read_text("utf-8"))

    def test_changed_files_are_counted(self):
        (self.root / "file").write_text("two\n", "utf-8")
        (self.root / "new").write_text("new\n", "utf-8")
        code, lines = self.run_gates(GOOD)
        self.assertEqual(code, 0)
        self.assertIn("(2 changed files, not committed)", lines[0])

    def test_a_run_during_which_the_files_change_has_no_version(self):
        for name in ["file", "new"]:  # `new` is not in git, and changes again in the second run
            path = str(self.root / name)
            gate = Gate("edit", "a", (python(f"open({path!r}, 'a').write('x')"),))
            for _ in range(2):
                code, lines = self.run_gates(gate)
                self.assertEqual(code, 1)
                self.assertIn("the version changed during the run", lines[-1])

    def test_a_choice_says_what_did_not_run(self):
        code, lines = self.run_gates(BAD, GOOD, arguments=("good",))
        self.assertEqual((code, lines[-2:]), (0, ["not run bad", "all 1 gates passed of those chosen"]))
        self.assertEqual(self.run_gates(BAD, GOOD, arguments=("--skip", "bad"))[0], 0)
        for arguments in [("god",), ("good", "--skip", "good")]:
            with self.assertRaises(SystemExit) as stopped, redirect_stderr(io.StringIO()):
                self.run_gates(GOOD, arguments=arguments)
            self.assertNotEqual(stopped.exception.code, 0)


class Counting(unittest.TestCase):
    def test_the_summary_of_each_test_runner(self):
        for runner, log, expected in [
            (
                "cargo",
                "test result: ok. 12 passed; 0 failed; 3 ignored; 0 measured; 9 filtered out\n"
                "test a_line_with_7_failed ... ok\n"
                "test result: FAILED. 1 passed; 2 failed; 0 ignored; 0 measured; 0 filtered out\n",
                Counts(13, 2, 3),
            ),
            ("pytest", "== 1 failed, 40 passed, 2 skipped, 1 error in 3.21s ==\n", Counts(40, 2, 2)),
            ("pytest", "44 passed, 1 warning in 0.51s\n", Counts(44, 0, 0)),
            (
                "vitest",
                " Test Files  1 failed | 30 passed (31)\n"
                "      Tests  2 failed | 400 passed | 1 skipped (403)\n",
                Counts(400, 2, 1),
            ),
            ("unittest", "Ran 9 tests in 0.1s\n\nOK\n", Counts(9, 0, 0)),
            (
                "unittest",
                "Ran 9 tests in 0.1s\n\nFAILED (failures=1, errors=2, skipped=3)\n",
                Counts(3, 3, 3),
            ),
        ]:
            self.assertEqual(COUNTERS[runner](log), expected, log)


class TheList(unittest.TestCase):
    def test_names_are_unique_and_two_lanes_at_most_build_rust(self):
        names = [gate.name for gate in GATES]
        self.assertEqual(len(names), len(set(names)))
        builds = re.compile(r"cargo (clippy|test|run|build)|build-demos|demo-parity")
        lanes = {g.lane for g in GATES for s in g.steps if builds.search(" ".join(s))}
        self.assertEqual(lanes, {"debug", "release"})

    def test_ci_leaves_the_same_tests_out(self):
        ci = (ROOT / ".github/workflows/ci.yml").read_text("utf-8")
        self.assertEqual(set(re.findall(r"--skip ([\w:]+)", ci)), set(NOT_IN_WHOLE_STUDY))

    def test_agents_md_names_every_gate(self):
        text = (ROOT / "AGENTS.md").read_text("utf-8")
        gates = text.split("## Verification Gates")[1].split("\n## ")[0]
        self.assertEqual({g.name for g in GATES} - set(re.findall(r"`([\w-]+)`", gates)), set())


if __name__ == "__main__":
    unittest.main()
