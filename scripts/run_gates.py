#!/usr/bin/env python3
"""Run the verification gates of ``AGENTS.md`` and say which of them failed.

    python3 scripts/run_gates.py                   # all of them
    python3 scripts/run_gates.py fmt clippy test   # some of them
    python3 scripts/run_gates.py --skip book web
    python3 scripts/run_gates.py --list

Each gate is in a lane. Lanes run at the same time, the gates of a lane one after another. Only
two lanes build Rust: Cargo locks a build folder, so two gates of one profile would wait for each
other anyway. ``--serial`` runs one gate at a time, for a machine that is busy.

The output of a gate is printed in full when the gate ends, and kept in ``target/gates/``. A gate
that fails does not stop the others. The last line names the gates that failed, and the exit code
is then 1. A gate fails if a step ends with another code than 0, if its program is missing, if a
test run shows a failed test or no passed one, or if it never ran. The commit is printed first; if
the commit or the files in git change during the run, the run fails, because its result belongs to
no version.
"""

from __future__ import annotations

import argparse
import hashlib
import os
import re
import shlex
import shutil
import subprocess
import sys
import tempfile
import threading
import time
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
LOGS = ROOT / "target/gates"

# CI leaves the same tests out and says why (`.github/workflows/ci.yml`, job `whole-study`).
NOT_IN_WHOLE_STUDY = (
    "every_preset_reproduces_its_golden_log_hash",
    "every_preset_runs_the_same_with_the_renamed_arm",
    "a_preset_under_another_name_has_its_golden_log_hash",
    "every_preset_is_free_of_the_values_that_it_is_said_not_to_use",
    "no_whole_run_differs_in_a_turned_or_moved_cell",
    "a_setting_changes_the_run_or_somebody_says_why_not",
    "stereo_glare_win_rates",
    "mesh_render::tests::timing",
    "mesh_render::tests::photometric_timing",
    "mesh_render::tests::write_example_pngs",
)


@dataclass(frozen=True)
class Gate:
    """Commands that must all end with 0, run in this order until one does not."""

    name: str
    lane: str
    steps: tuple[tuple[str, ...], ...]
    folder: str = "."
    # The test runner whose summary the log must hold: a key of `COUNTERS`.
    tests: str | None = None
    # Programs that a step would do without, and so pass without its check.
    needs: tuple[str, ...] = ()


def step(command: str) -> tuple[str, ...]:
    return tuple(command.split())


NO_PRIVATE_FILES = """tracked="$(git ls-files assets/privatepieces)" || exit 1
[ -z "$tracked" ] || { echo "local workpieces are in git: $tracked"; exit 1; }"""

GATES = (
    Gate("fmt", "debug", (step("cargo fmt --all -- --check"),)),
    Gate(
        "clippy",
        "debug",
        (step("cargo clippy --workspace --all-targets --locked -- -D warnings"),),
    ),
    Gate(
        "test", "debug", (step("cargo test --workspace --locked --no-fail-fast"),), tests="cargo"
    ),
    Gate(
        "regress",
        "release",
        (step("cargo run --release --locked -p vg-cli -- regress --check --wall-factor 8"),),
    ),
    Gate(
        "whole-study",
        "release",
        (
            step("python3 scripts/fetch_robot.py abb_irb1200_5_90"),
            (
                *step("cargo test --release --locked --workspace --no-fail-fast -- --ignored"),
                *(word for name in NOT_IN_WHOLE_STUDY for word in ("--skip", name)),
            ),
            step(
                "cargo test --release --locked --workspace --lib"
                " frames_without_robot_occluders_are_unchanged"
            ),
        ),
        tests="cargo",
    ),
    Gate(
        "book",
        "release",
        (
            step("book/build-demos.sh"),
            step("book/check-demo-parity.sh"),
            step("mdbook build book"),
        ),
        # `book.toml` marks the link check optional, so mdbook passes without it.
        needs=("mdbook-katex", "mdbook-linkcheck"),
    ),
    Gate("deny", "scripts", (step("cargo deny --locked check"),)),
    Gate("private-files", "scripts", (("bash", "-c", NO_PRIVATE_FILES),)),
    Gate("docs", "scripts", (step("python3 scripts/check_docs.py"),)),
    Gate("robot-names", "scripts", (step("python3 scripts/check_robot_names.py"),)),
    Gate(
        "workpieces", "scripts", (step("python3 scripts/build_workpiece_models.py --check"),)
    ),
    Gate(
        "scripts",
        "scripts",
        (step("python3 -m unittest discover -s scripts -p test_*.py"),),
        tests="unittest",
    ),
    Gate(
        "ml",
        "scripts",
        (step("uv run --project ml --locked --with pytest --with httpx pytest ml/tests"),),
        tests="pytest",
    ),
    Gate(
        "web",
        "web",
        (
            step("bun install --frozen-lockfile"),
            step("bun run typecheck"),
            step("bun run test"),
            step("bun run build"),
        ),
        folder="web",
        tests="vitest",
    ),
)


@dataclass(frozen=True)
class Counts:
    passed: int = 0
    failed: int = 0
    ignored: int = 0

    def __str__(self) -> str:
        return f"{self.passed} passed, {self.failed} failed, {self.ignored} ignored"


def _named(lines: list[str]) -> Counts:
    """The sum of the counts in lines such as `2 failed | 120 passed | 1 skipped`."""

    def total(names: str) -> int:
        return sum(int(n) for line in lines for n in re.findall(rf"(\d+) (?:{names})\b", line))

    return Counts(total("passed"), total("failed|errors?"), total("ignored|skipped"))


def _unittest(log: str) -> Counts:
    ran = sum(map(int, re.findall(r"^Ran (\d+) tests? in ", log, re.M)))
    results = " ".join(re.findall(r"^(?:OK|FAILED) \((.+)\)$", log, re.M))

    def total(names: str) -> int:
        return sum(map(int, re.findall(rf"\b(?:{names})=(\d+)", results)))

    failed, skipped = total("failures|errors"), total("skipped")
    return Counts(ran - failed - skipped, failed, skipped)


COUNTERS = {
    "cargo": lambda log: _named(re.findall(r"^test result: .+$", log, re.M)),
    "pytest": lambda log: _named(re.findall(r"^.*\b\d+ \w+.* in [\d.]+s\b.*$", log, re.M)),
    "vitest": lambda log: _named(re.findall(r"^\s*Tests  .+$", log, re.M)),
    "unittest": _unittest,
}


@dataclass(frozen=True)
class Result:
    problem: str | None  # None if the gate passed
    seconds: float = 0.0
    counts: Counts | None = None


def run_steps(gate: Gate, root: Path, log: Path) -> str | None:
    """Run the steps into `log`; what is wrong, or None."""
    for program in gate.needs:
        if shutil.which(program) is None:
            log.write_text(f"`{program}` is not installed\n", "utf-8")
            return f"`{program}` is not installed"
    # Two tests write to a fixed name in the temporary folder.
    with tempfile.TemporaryDirectory(prefix="vg-gate-") as scratch, log.open("wb") as out:
        env = {"CARGO_INCREMENTAL": "0", **os.environ, "NO_COLOR": "1", "TMPDIR": scratch}
        for command in gate.steps:
            out.write(f"$ {shlex.join(command)}\n".encode())
            out.flush()
            try:
                code = subprocess.run(
                    command,
                    cwd=root / gate.folder,
                    env=env,
                    stdin=subprocess.DEVNULL,
                    stdout=out,
                    stderr=subprocess.STDOUT,
                    check=False,
                ).returncode
            except OSError as error:
                out.write(f"{error}\n".encode())
                return f"`{command[0]}` did not start"
            if code != 0:
                return f"exit code {code} of `{shlex.join(command)[:60]}`"
    return None


def run_gate(gate: Gate, root: Path, log: Path) -> Result:
    start = time.monotonic()
    problem = run_steps(gate, root, log)
    counts = None
    if gate.tests:
        counts = COUNTERS[gate.tests](log.read_text("utf-8", "replace"))
        if problem is None and counts.failed:
            problem = "a test failed, but the exit code was 0"
        elif problem is None and not counts.passed:
            problem = "no test passed"
    return Result(problem, time.monotonic() - start, counts)


def run_all(gates: Sequence[Gate], root: Path, logs: Path, serial: bool) -> dict[str, Result]:
    """Run the lanes at the same time. A gate that is not in the answer did not end."""
    results: dict[str, Result] = {}
    printing, stop = threading.Lock(), threading.Event()

    def run_lane(lane: Sequence[Gate]) -> None:
        for gate in lane:
            if stop.is_set():
                return
            log = logs / f"{gate.name}.log"
            with printing:
                print(f"start   {gate.name}", flush=True)
            result = run_gate(gate, root, log)
            with printing:
                print(f"\n===== {gate.name} =====\n{log.read_text('utf-8', 'replace')}")
                print(line_of(gate.name, result), flush=True)
            results[gate.name] = result

    names = ["all"] if serial else list(dict.fromkeys(gate.lane for gate in gates))
    lanes = [[g for g in gates if serial or g.lane == name] for name in names]
    threads = [threading.Thread(target=run_lane, args=(lane,)) for lane in lanes]
    for thread in threads:
        thread.start()
    try:
        for thread in threads:
            thread.join()
    except KeyboardInterrupt:  # the running programs get it from the terminal, too
        stop.set()
        for thread in threads:
            thread.join()
    return results


def line_of(name: str, result: Result) -> str:
    text = f"{'FAILED' if result.problem else 'passed'}  {name:<14}{result.seconds:6.0f} s"
    return text + "".join(f"  {part}" for part in (result.counts, result.problem) if part)


def git(root: Path, *arguments: str) -> str:
    command = ["git", "-C", str(root), *arguments]
    return subprocess.run(command, capture_output=True, text=True, check=True).stdout


def version(root: Path) -> tuple[str, str]:
    """The commit with the number of changed files, and a hash of the changes."""
    status = git(root, "status", "--porcelain")
    changed = len(status.splitlines())
    state = f"{changed} changed files, not committed" if changed else "clean"
    new = git(root, "ls-files", "-z", "--others", "--exclude-standard").split("\0")
    digest = hashlib.sha256((status + git(root, "diff", "--binary", "HEAD")).encode())
    for path in filter(None, new):
        digest.update((root / path).read_bytes())
    return f"{git(root, 'rev-parse', 'HEAD').strip()} ({state})", digest.hexdigest()


def main(
    arguments: Sequence[str] | None = None,
    gates: Sequence[Gate] = GATES,
    root: Path = ROOT,
    logs: Path = LOGS,
) -> int:
    names = [gate.name for gate in gates]
    parser = argparse.ArgumentParser(description="Run the verification gates of AGENTS.md.")
    parser.add_argument("gates", nargs="*", metavar="GATE", help="only these gates")
    parser.add_argument("--skip", nargs="+", default=[], metavar="GATE", help="not these gates")
    parser.add_argument("--serial", action="store_true", help="one gate at a time")
    parser.add_argument("--list", action="store_true", help="show the gates and their commands")
    chosen = parser.parse_args(arguments)
    if unknown := sorted({*chosen.gates, *chosen.skip} - set(names)):
        parser.error(f"no gate {', '.join(unknown)}; there are {', '.join(names)}")
    if chosen.list:
        for gate in gates:
            for command in gate.steps:
                print(f"{gate.name:<14}{shlex.join(command)}")
        return 0
    selected = [g for g in gates if g.name in (chosen.gates or names) and g.name not in chosen.skip]
    if not selected:
        parser.error("no gate is left to run")

    before = version(root)
    print(f"commit  {before[0]}", flush=True)
    logs.mkdir(parents=True, exist_ok=True)
    results = run_all(selected, root, logs, chosen.serial)
    after = version(root)

    print(f"\ncommit  {before[0]}\nlogs    {logs}")
    for gate in selected:
        print(line_of(gate.name, results.get(gate.name, Result("did not end"))))
    left_out = [name for name in names if name not in {gate.name for gate in selected}]
    if left_out:
        print(f"not run {', '.join(left_out)}")
    failed = [g.name for g in selected if g.name not in results or results[g.name].problem]
    if after != before:
        failed.append(f"the version changed during the run, now {after[0]}")
    if failed:
        print(f"FAILED: {', '.join(failed)}", flush=True)
        return 1
    print(f"all {len(selected)} gates passed" + (" of those chosen" if left_out else ""))
    return 0


if __name__ == "__main__":
    sys.exit(main())
