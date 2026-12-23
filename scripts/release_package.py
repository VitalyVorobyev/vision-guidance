#!/usr/bin/env python3
"""Build the release archives. Used by `.github/workflows/release-package.yml`.

    python3 scripts/release_package.py version [--tag v0.1.0]        print the version, check the tag
    python3 scripts/release_package.py commit SHA --repository OWNER/NAME
    python3 scripts/release_package.py notes --out notes.md [--tag v0.1.0]
    python3 scripts/release_package.py content --out content --rust-licenses rust.txt
    python3 scripts/release_package.py archive --content content --binary vg-server \
        --platform linux-x86_64 --out dist

`content` holds what every platform shares: the web page, the assets and the licences.
`archive` adds the executable and packs both.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import tarfile
import tomllib
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
TEXTS = ROOT / "scripts/release"
REPOSITORY = "https://github.com/VitalyVorobyev/vision-guidance"

# What `vg-server` reads at run time. Everything else under `assets/` is for tests, studies
# and authoring, or is compiled into the executable.
OWN_ASSETS = [
    # With the robots that these cells name (`robot_files`).
    "cells/*.json",
    "workpieces/bead_snowflake/*.glb",
    "workpieces/dome_fixture/*.glb",
    "workpieces/turned_housing/*.glb",
    "priors/*.json",
]
# Results of pretrained models with their images, and what must be said about them. The Vision
# Lab and the scenario `g7_clutter_learned` need them.
MODEL_RESULTS = [
    "priors/learned/l1_clutter/**/*.json",
    "priors/learned/l1_clutter_lit/**/*.json",
    "priors/learned/l4_variant_tier_c/**/*.json",
    "proposals/g7_clutter_learned.json",
    "datasets/l4_variant_tier_c/*.json",
    "datasets/l4_variant_tier_c/frames/*.png",
]
# The cell that the executable holds; the server lists the others of `assets/cells`.
BUILT_IN_CELL = "ur5e-bench.json"
# The file that `vg_eval::install` recognises a package by. Nothing else may write it.
MARKER = "assets/vision-guidance-release.json"
# Each group with its text for `licenses/`. Remove the line of a group, or of one workpiece
# above, to leave it out of the archive; the smoke test then expects it to be missing.
GROUPS = {
    "data.md": OWN_ASSETS,
    "model-results.md": MODEL_RESULTS,
}

# GitHub refuses a release text of more than 125,000 characters.
MAX_NOTES = 120_000


class ReleaseError(RuntimeError):
    """The release cannot be built as asked."""


def workspace_version(root: Path = ROOT) -> str:
    """Version of the workspace in `Cargo.toml`."""
    with (root / "Cargo.toml").open("rb") as f:
        return tomllib.load(f)["workspace"]["package"]["version"]


def check_tag(tag: str, version: str) -> None:
    """`tag` must be `v<version>`."""
    if tag != f"v{version}":
        raise ReleaseError(f"tag {tag} does not name the workspace version {version} (Cargo.toml)")


def commit_refusal(position: str, runs: list[dict]) -> str | None:
    """Why a commit may not be released, or None if it may.

    `position` is the commit's place relative to `main` as GitHub's compare API names it, and
    `runs` are the CI runs for a push of exactly this commit to `main`, newest first.
    """
    if position not in ("identical", "behind"):
        return "it is not on main"
    if not runs:
        return "CI has not run on it; only the last commit of a push to main gets a run"
    if runs[0]["status"] != "completed":
        return "its CI run has not finished; run this workflow again when it has"
    if runs[0]["conclusion"] != "success":
        return f"its CI run ended with `{runs[0]['conclusion']}`"
    return None


def check_commit(repository: str, commit: str) -> None:
    """The commit must be on `main` and have a green CI run. Asks GitHub through `gh`."""

    def ask(path: str) -> dict:
        answer = subprocess.run(
            ["gh", "api", f"repos/{repository}/{path}"], capture_output=True, text=True, check=False
        )
        if answer.returncode != 0:
            raise ReleaseError(f"cannot check commit {commit}: {answer.stderr.strip()}")
        return json.loads(answer.stdout)

    position = ask(f"compare/main...{commit}")["status"]
    runs = ask(f"actions/workflows/ci.yml/runs?head_sha={commit}&event=push&branch=main")
    if refusal := commit_refusal(position, runs["workflow_runs"]):
        raise ReleaseError(f"commit {commit} may not be released: {refusal}")


def changelog_section(text: str, heading: str) -> str | None:
    """Body of the section `## [heading]`, or None."""
    start = re.search(rf"^## \[{re.escape(heading)}\].*$", text, re.MULTILINE)
    if start is None:
        return None
    rest = text[start.end() :]
    end = re.search(r"^## ", rest, re.MULTILINE)
    return rest[: end.start() if end else None].strip()


def absolute_links(text: str, ref: str) -> str:
    """Relative links work in the repository only; point them at the files of `ref`."""
    return re.sub(
        r"\]\((?!https?:|mailto:|#)(?:\./)?([^)]+)\)",
        lambda m: f"]({REPOSITORY}/blob/{ref}/{m[1]})",
        text,
    )


def release_notes(changelog: str, version: str, tag: str | None) -> str:
    """The changelog section of `version`. Without a tag, the unreleased one will do."""
    section = changelog_section(changelog, version)
    if not section and tag is None:
        section = changelog_section(changelog, "Unreleased")
    if not section:
        raise ReleaseError(f"CHANGELOG.md has no section [{version}], or it is empty")
    ref = tag or "main"
    notes = absolute_links(section, ref)
    if len(notes) > MAX_NOTES:
        notes = notes[: notes.rfind("\n", 0, MAX_NOTES)]
        notes += f"\n\nThe rest is in the [changelog]({REPOSITORY}/blob/{ref}/CHANGELOG.md)."
    return notes + "\n"


def robot_files(root: Path, tracked: set[Path], notice: str) -> list[Path]:
    """The files of every robot that a tracked cell of `assets/cells` names: manifest, URDF,
    licence and meshes.

    The licence text `notice` must name the folder of each robot. Only the robot of the built-in
    cell is in git; `scripts/fetch_robot.py` copies the others from etendue. The built-in cell
    needs all meshes of its robot, which are built and not in git. Of another robot only the
    meshes in git are packed; without them the Studio draws a simplified arm.
    """
    files = []
    for cell in sorted(tracked.intersection((root / "assets/cells").glob("*.json"))):
        named = json.loads(cell.read_text("utf-8"))["scene"]["robots"][0]["manifest"]
        manifest = Path(os.path.normpath(cell.parent / named))
        folder = manifest.parent
        shown = folder.relative_to(root).as_posix()
        if f"`{shown}`" not in notice:
            raise ReleaseError(f"scripts/release/data.md does not name `{shown}` and its licence")
        needed = [manifest]
        if manifest.is_file():
            robot = json.loads(manifest.read_text("utf-8"))
            needed += [Path(os.path.normpath(folder / robot["urdf"])), folder / "LICENSE"]
        for file in needed:
            if not file.is_file():
                raise ReleaseError(
                    f"{file.relative_to(root).as_posix()} is missing; "
                    f"run scripts/fetch_robot.py {folder.name}"
                )
        meshes = [folder / visual["mesh"] for visual in robot["visuals"]]
        if cell.name == BUILT_IN_CELL:
            for mesh in meshes:
                if not mesh.is_file() or mesh.stat().st_size == 0:
                    raise ReleaseError(
                        f"{mesh.relative_to(root).as_posix()} is missing; "
                        "run scripts/fetch-robot-meshes.sh"
                    )
        else:
            meshes = [mesh for mesh in meshes if mesh in tracked]
        files += needed + meshes
    return files


def copy_assets(root: Path, out: Path, notice: str) -> None:
    """Copy the files of the `GROUPS` that git tracks, and the robots of the cells.

    Every pattern must match.
    """
    listed = subprocess.run(
        ["git", "ls-files", "-z", "assets"], cwd=root, capture_output=True, text=True, check=True
    )
    tracked = {root / name for name in listed.stdout.split("\0") if name}
    files = []
    for pattern in [p for group in GROUPS.values() for p in group]:
        matches = sorted(tracked.intersection((root / "assets").glob(pattern)))
        if not matches:
            raise ReleaseError(f"assets/{pattern} matches no file in git")
        files += matches
    files += robot_files(root, tracked, notice)
    for file in files:
        target = out / file.relative_to(root)
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(file, target)


def web_licenses(root: Path) -> str:
    """Licences of the bundled scripts, which Vite lists, and of the styles and fonts, which
    it does not."""
    web = root / "web"
    text = (web / "dist/THIRD-PARTY-LICENSES.md").read_text("utf-8")
    names = [n for n in json.loads((web / "package.json").read_text("utf-8"))["dependencies"]]
    fonts = [n for n in names if n.startswith("@fontsource")]
    if not fonts:
        raise ReleaseError("no @fontsource package in web/package.json: check the font licences")
    for name in ["tailwindcss", *fonts]:
        licence = (web / "node_modules" / name / "LICENSE").read_text("utf-8").strip()
        text += f"\n## {name}\n\n{licence}\n"
    return text


def build_content(root: Path, out: Path, rust_licenses: Path) -> None:
    """Collect everything but the executable in `out`."""
    if out.exists():
        raise ReleaseError(f"{out} exists")
    dist = root / "web/dist"
    if not (dist / "index.html").is_file():
        raise ReleaseError("web/dist is missing; run `bun run build` in web/")
    shutil.copytree(
        dist, out / "web", ignore=shutil.ignore_patterns("*.map", "THIRD-PARTY-LICENSES.md")
    )
    copy_assets(root, out, (TEXTS / "data.md").read_text("utf-8"))
    version = workspace_version(root)
    (out / MARKER).write_text(json.dumps({"vision-guidance": version}) + "\n", "utf-8")
    licenses = out / "licenses"
    licenses.mkdir()
    (licenses / "web.md").write_text(web_licenses(root), "utf-8")
    rust = rust_licenses.read_text("utf-8")
    if "MIT License" not in rust:
        raise ReleaseError(f"{rust_licenses} lists no licences")
    (licenses / "rust.txt").write_text(rust, "utf-8")
    for name in GROUPS:
        shutil.copyfile(TEXTS / name, licenses / name)
    for name in ["LICENSE-MIT", "LICENSE-APACHE"]:
        shutil.copyfile(root / name, out / name)
    readme = (TEXTS / "README.txt").read_text("utf-8")
    (out / "README.txt").write_text(readme.replace("@VERSION@", version), "utf-8")
    files = sorted(f.relative_to(out).as_posix() for f in out.rglob("*") if f.is_file())
    (licenses / "files.txt").write_text("\n".join(files) + "\n", "utf-8")


def build_archive(content: Path, binary: Path, version: str, platform: str, out: Path) -> Path:
    """Pack `content` and `binary` under one top folder; write the archive and its SHA-256."""
    top = f"vision-guidance-v{version}-{platform}"
    files = {f.relative_to(content).as_posix(): f for f in content.rglob("*") if f.is_file()}
    files[binary.name] = binary
    out.mkdir(parents=True, exist_ok=True)
    if platform.startswith("windows"):
        archive = out / f"{top}.zip"
        with zipfile.ZipFile(archive, "w", zipfile.ZIP_DEFLATED, compresslevel=9) as z:
            for name in sorted(files):
                z.write(files[name], f"{top}/{name}")
    else:
        archive = out / f"{top}.tar.gz"

        def plain(info: tarfile.TarInfo) -> tarfile.TarInfo:
            info.uid = info.gid = 0
            info.uname = info.gname = ""
            info.mode = 0o755 if info.name == f"{top}/{binary.name}" else 0o644
            return info

        with tarfile.open(archive, "w:gz", compresslevel=9) as t:
            for name in sorted(files):
                t.add(files[name], f"{top}/{name}", filter=plain)
    digest = hashlib.sha256(archive.read_bytes()).hexdigest()
    with (out / f"{archive.name}.sha256").open("w", encoding="ascii", newline="\n") as f:
        f.write(f"{digest}  {archive.name}\n")
    return archive


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    commands = parser.add_subparsers(dest="command", required=True)
    version = commands.add_parser("version")
    version.add_argument("--tag")
    commit = commands.add_parser("commit")
    commit.add_argument("sha")
    commit.add_argument("--repository", required=True)
    notes = commands.add_parser("notes")
    notes.add_argument("--tag")
    notes.add_argument("--out", type=Path, required=True)
    content = commands.add_parser("content")
    content.add_argument("--out", type=Path, required=True)
    content.add_argument("--rust-licenses", type=Path, required=True)
    archive = commands.add_parser("archive")
    archive.add_argument("--content", type=Path, required=True)
    archive.add_argument("--binary", type=Path, required=True)
    archive.add_argument("--platform", required=True)
    archive.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    try:
        if args.command == "version":
            if args.tag:
                check_tag(args.tag, workspace_version())
            print(workspace_version())
        elif args.command == "commit":
            check_commit(args.repository, args.sha)
            print(f"{args.sha} is on main and its CI run is green")
        elif args.command == "notes":
            text = (ROOT / "CHANGELOG.md").read_text("utf-8")
            args.out.write_text(release_notes(text, workspace_version(), args.tag), "utf-8")
        elif args.command == "content":
            build_content(ROOT, args.out, args.rust_licenses)
        else:
            path = build_archive(
                args.content, args.binary, workspace_version(), args.platform, args.out
            )
            print(f"{path.name}: {path.stat().st_size / 1e6:.1f} MB")
    except ReleaseError as e:
        print(f"error: {e}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
