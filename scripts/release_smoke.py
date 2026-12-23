#!/usr/bin/env python3
"""Check a release archive the way a user meets it: unpack it, start the server from an empty
folder, and use the page, the catalogue, the data files and a few short runs.

    python3 release_smoke.py vision-guidance-v0.1.0-linux-x86_64.tar.gz --version 0.1.0

Run it where the source checkout does not exist, as on a user's machine. In a GitHub workflow
it sets the output `sha256` to the checksum of the archive it tested. Needs only the Python
standard library.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import shutil
import socket
import subprocess
import sys
import tarfile
import tempfile
import time
import urllib.error
import urllib.request
import zipfile
from pathlib import Path

# Runs, with the file of the package that each reads.
RUNS = {
    "e4_eye_in_hand_contour_follow": None,
    "e6_prior_guided_acquisition_scaled": "assets/priors/e6_variant_prior.json",
    "g7_clutter_learned": "assets/proposals/g7_clutter_learned.json",
}
# The run in every further cell.
CELL_RUN = "e4_eye_in_hand_contour_follow"
WORKPIECES = ["dome_fixture", "bead_snowflake", "turned_housing"]


def check(ok: object, what: str) -> None:
    """Report one check; stop at the first that fails."""
    print(f"{'ok  ' if ok else 'FAIL'}  {what}", flush=True)
    if not ok:
        raise SystemExit(1)


def unpack(archive: Path, into: Path) -> Path:
    """Unpack and return the one top folder."""
    if archive.suffix == ".zip":
        with zipfile.ZipFile(archive) as z:
            z.extractall(into)
    else:
        with tarfile.open(archive) as t:
            t.extractall(into, filter="data")
    top = list(into.iterdir())
    check(len(top) == 1 and archive.name.startswith(top[0].name), f"one top folder: {top[0].name}")
    return top[0]


def free_port() -> int:
    """A port nobody listens on."""
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class Server:
    """The running server."""

    def __init__(self, exe: Path, cwd: Path, log: Path) -> None:
        self.base = f"http://127.0.0.1:{(port := free_port())}"
        self.log = log
        with log.open("wb") as out:
            self.process = subprocess.Popen(
                [exe, "--port", str(port)], cwd=cwd, stdout=out, stderr=subprocess.STDOUT
            )

    def get(self, path: str, body: object = None) -> bytes:
        """GET, or POST when there is a body."""
        data = None if body is None else json.dumps(body).encode()
        request = urllib.request.Request(
            self.base + path, data, {"Content-Type": "application/json"}
        )
        try:
            with urllib.request.urlopen(request, timeout=300) as response:
                return response.read()
        except urllib.error.HTTPError as e:
            check(False, f"{path}: status {e.code}, {e.read(500).decode('utf-8', 'replace')}")
            raise

    def json(self, path: str, body: object = None) -> object:
        """The parsed answer."""
        return json.loads(self.get(path, body))

    def wait(self) -> bool:
        """Wait until the server answers."""
        for _ in range(150):
            if self.process.poll() is not None:
                return False
            try:
                self.get("/api/health")
                return True
            except OSError:
                time.sleep(0.2)
        return False


def check_model_results(server: Server) -> None:
    """The data of the Vision Lab."""
    studies = server.json("/api/learned/studies")
    check(len(studies) == 2, "Vision Lab: both studies")
    for study in studies:
        scene = study["scenes"][0]["id"]
        found = server.json(f"/api/learned/studies/{study['study_id']}/scenes/{scene}")
        check(found["png_base64"], f"{study['study_id']}: scene {scene}")
    transfer = server.json("/api/learned/l4/catalog")
    scene = transfer["scenes"][0]["id"]
    check(server.json(f"/api/learned/l4/scenes/{scene}"), f"variant transfer: scene {scene}")
    image = Path(transfer["scenes"][0]["image_path"]).name
    check(server.get(f"/api/learned/l4/images/{image}")[1:4] == b"PNG", f"image {image}")


def check_server(server: Server, version: str, files: set[str]) -> None:
    """Every kind of file and answer the Studio needs. What the package leaves out on purpose,
    because `files` does not list it, is reported and skipped."""
    check(server.json("/api/health")["version"] == version, f"the server reports {version}")

    page = server.get("/").decode()
    check('<div id="root">' in page, "the page is served")
    for asset in re.findall(r'(?:src|href)="(/assets/[^"]+)"', page):
        data = server.get(asset)
        check(len(data) > 1000 and b"<!doctype html>" not in data[:100].lower(), asset)

    shown = server.json("/api/scenarios")
    every = {s["slug"] for s in server.json("/api/scenarios?include=regression")}
    check(shown and every.issuperset(RUNS), f"catalogue: {len(shown)} shown, {len(every)} in all")

    robot = server.json("/api/robot")
    check(robot["meshes_available"], "the robot has its meshes")
    for visual in robot["visuals"]:
        mesh = server.get(robot["assets_url"] + visual["mesh"])
        check(mesh[:4] == b"glTF", f"{visual['mesh']} ({len(mesh)} bytes)")
    check(b"Redistribution" in server.get(robot["assets_url"] + "LICENSE"), "the robot's licence")

    cells = server.json("/api/cells")["cells"]
    ready = {c["name"] for c in cells if c["state"] == "ready"}
    packed = {Path(f).stem for f in files if f.startswith("assets/cells/")}
    problems = [f"{c['name']}: {p}" for c in cells for p in c["problems"]]
    check(packed and ready == packed, f"cells to choose from: {sorted(ready)} {problems or ''}")

    for cell in cells:
        if cell["built_in"] or cell["state"] != "ready":
            continue
        run = server.json("/api/run", {"scenario": CELL_RUN, "cell": cell["id"]})
        steps = len(run["log"]["steps"])
        named = run["log"]["cell"] == cell["id"]
        check(named and steps > 100, f"run {CELL_RUN} in {cell['name']}: {steps} steps")

    for slug in WORKPIECES:
        if f"assets/workpieces/{slug}/{slug}.glb" not in files:
            print(f"--    left out: workpiece mesh {slug}")
            continue
        mesh = server.get(f"/api/workpieces/{slug}/model.glb")
        check(mesh[:4] == b"glTF", f"workpiece {slug}")

    if "licenses/model-results.md" in files:
        check_model_results(server)
    else:
        print("--    left out: results of pretrained models")

    for slug, file in RUNS.items():
        if file and file not in files:
            print(f"--    left out: run {slug}")
            continue
        start = time.monotonic()
        run = server.json("/api/run", {"scenario": slug})
        steps = len(run["log"]["steps"])
        frame = server.json(f"/api/runs/{run['run_id']}/frame/0")
        check(steps > 100 and frame["png_base64"], f"run {slug}: {steps} steps")
        print(f"      {time.monotonic() - start:.1f} s", flush=True)


def check_alone(exe: Path, tmp: Path) -> None:
    """Without its data files the server must stop and say so. If it starts, a source checkout
    is within reach, and the other checks would prove nothing."""
    alone = tmp / "alone"
    alone.mkdir()
    copy = shutil.copy2(exe, alone)
    try:
        run = subprocess.run(
            [copy, "--port", str(free_port())],
            capture_output=True,
            text=True,
            timeout=20,
            check=False,
        )
        refused = run.returncode != 0 and "data files are missing" in run.stderr
    except subprocess.TimeoutExpired:
        refused = False
    check(refused, "the executable alone refuses to start")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("archive", type=Path)
    parser.add_argument("--version", help="the version the archive must have")
    parser.add_argument(
        "--alone",
        action="store_true",
        help="`archive` is an executable; check only that it refuses to start on its own",
    )
    args = parser.parse_args()
    if args.alone:
        with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as tmp:
            check_alone(args.archive.resolve(), Path(tmp))
        return 0
    if not args.version:
        parser.error("--version is required to test an archive")
    archive = args.archive.resolve()

    digest, name = Path(f"{archive}.sha256").read_text("ascii").split()
    actual = hashlib.sha256(archive.read_bytes()).hexdigest()
    check(name == archive.name and digest == actual, "checksum")

    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as tmp:
        top = unpack(archive, Path(tmp, "unpacked"))
        exe = next(top.glob("vg-server*"))
        files = set((top / "licenses/files.txt").read_text("utf-8").split())
        lost = sorted(f for f in files if not (top / f).is_file())
        check(files and not lost, f"all {len(files)} listed files are there {lost[:3] or ''}")
        for name in ["README.txt", "LICENSE-MIT", "LICENSE-APACHE", "licenses/rust.txt"]:
            check(name in files, name)
        printed = subprocess.run([exe, "--version"], capture_output=True, text=True, check=True)
        check(printed.stdout.split() == ["vg-server", args.version], printed.stdout.strip())

        check_alone(exe, Path(tmp))

        empty = Path(tmp, "empty")
        empty.mkdir()
        server = Server(exe, empty, Path(tmp, "server.log"))
        try:
            check(server.wait(), "the server starts from an empty folder")
            check_server(server, args.version, files)
            check(not list(empty.iterdir()), "nothing was written to the working folder")
        except BaseException:
            print(server.log.read_text("utf-8", "replace")[-4000:], file=sys.stderr)
            raise
        finally:
            server.process.kill()
            server.process.wait()
    print("The package works.")
    if output := os.environ.get("GITHUB_OUTPUT"):
        with open(output, "a", encoding="ascii") as f:
            f.write(f"sha256={actual}\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
