"""Tests of `release_package.py`: tag check, release text and archives."""

import hashlib
import json
import subprocess
import tarfile
import tempfile
import tomllib
import unittest
import zipfile
from pathlib import Path

import release_package as rp

ROBOT_FILES = ["robot.json", "arm.urdf", "LICENSE"]
CHANGELOG = """# Changelog

## [Unreleased]

- Next, see [status](docs/dev/status.md).

## [0.2.0] - 2027-01-02

- Second, [here](https://example.org) and [there](docs/a.md#part).

## [0.1.0]

- First.
"""


class Version(unittest.TestCase):
    def test_the_tag_must_name_the_version(self) -> None:
        rp.check_tag("v0.1.0", "0.1.0")
        for tag in ["0.1.0", "v0.1", "v0.1.0-rc.1", "v0.1.00"]:
            with self.assertRaises(rp.ReleaseError):
                rp.check_tag(tag, "0.1.0")

    def test_the_workspace_has_a_version(self) -> None:
        self.assertRegex(rp.workspace_version(), r"^\d+\.\d+\.\d+")


class Commit(unittest.TestCase):
    GREEN = {"status": "completed", "conclusion": "success"}

    def test_a_green_run_on_main_is_accepted(self) -> None:
        for position in ["identical", "behind"]:
            self.assertIsNone(rp.commit_refusal(position, [self.GREEN]))

    def test_everything_else_is_refused(self) -> None:
        red = {"status": "completed", "conclusion": "failure"}
        running = {"status": "in_progress", "conclusion": None}
        for position, runs, reason in [
            ("ahead", [self.GREEN], "not on main"),
            ("diverged", [self.GREEN], "not on main"),
            ("behind", [], "has not run"),
            ("identical", [running], "not finished"),
            ("identical", [running, self.GREEN], "not finished"),
            ("identical", [red, self.GREEN], "`failure`"),
            ("identical", [{"status": "completed", "conclusion": "cancelled"}], "`cancelled`"),
        ]:
            self.assertIn(reason, rp.commit_refusal(position, runs) or "accepted")


class Notes(unittest.TestCase):
    def test_a_section_ends_at_the_next_one(self) -> None:
        self.assertEqual(rp.changelog_section(CHANGELOG, "0.1.0"), "- First.")
        self.assertNotIn("First", rp.changelog_section(CHANGELOG, "0.2.0"))
        self.assertIsNone(rp.changelog_section(CHANGELOG, "0.1"))

    def test_relative_links_point_at_the_tag(self) -> None:
        notes = rp.release_notes(CHANGELOG, "0.2.0", "v0.2.0")
        self.assertIn("[here](https://example.org)", notes)
        self.assertIn(f"[there]({rp.REPOSITORY}/blob/v0.2.0/docs/a.md#part)", notes)

    def test_only_a_dry_run_may_use_the_unreleased_section(self) -> None:
        self.assertIn("Next", rp.release_notes(CHANGELOG, "0.3.0", None))
        with self.assertRaises(rp.ReleaseError):
            rp.release_notes(CHANGELOG, "0.3.0", "v0.3.0")

    def test_a_text_too_long_for_github_is_cut_at_a_line(self) -> None:
        long = "## [1.0.0]\n" + "- one line\n" * 20_000
        notes = rp.release_notes(long, "1.0.0", "v1.0.0")
        self.assertLess(len(notes), 125_000)
        self.assertIn("- one line\n\nThe rest is in the [changelog]", notes)


class Archives(unittest.TestCase):
    def setUp(self) -> None:
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = Path(tmp.name)
        (self.dir / "content/web").mkdir(parents=True)
        (self.dir / "content/web/index.html").write_text("page")
        self.exe = self.dir / "vg-server"
        self.exe.write_text("program")

    def test_the_executable_can_be_started(self) -> None:
        archive = rp.build_archive(
            self.dir / "content", self.exe, "0.1.0", "linux-x86_64", self.dir / "dist"
        )
        self.assertEqual(archive.name, "vision-guidance-v0.1.0-linux-x86_64.tar.gz")
        with tarfile.open(archive) as t:
            modes = {m.name.split("/", 1)[1]: m.mode for m in t.getmembers()}
        self.assertEqual(modes, {"vg-server": 0o755, "web/index.html": 0o644})
        digest, name = (self.dir / "dist" / f"{archive.name}.sha256").read_text().split()
        self.assertEqual(name, archive.name)
        self.assertEqual(digest, hashlib.sha256(archive.read_bytes()).hexdigest())

    def test_windows_gets_a_zip(self) -> None:
        archive = rp.build_archive(
            self.dir / "content", self.exe, "0.1.0", "windows-x86_64", self.dir / "dist"
        )
        with zipfile.ZipFile(archive) as z:
            self.assertIn("vision-guidance-v0.1.0-windows-x86_64/web/index.html", z.namelist())


class Assets(unittest.TestCase):
    def setUp(self) -> None:
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root, self.out = Path(tmp.name, "repo"), Path(tmp.name, "out")
        for pattern in [p for group in rp.GROUPS.values() for p in group if p != "cells/*.json"]:
            self.write(pattern.replace("**", "a").replace("*", "file"), "{}")
        self.cell(rp.BUILT_IN_CELL, "ur5e")
        subprocess.run(["git", "init", "-q", self.root], check=True)
        subprocess.run(["git", "add", "."], cwd=self.root, check=True)

    def write(self, name: str, text: str) -> None:
        file = self.root / "assets" / name
        file.parent.mkdir(parents=True, exist_ok=True)
        file.write_text(text)

    def cell(self, name: str, robot: str) -> None:
        manifest = {"manifest": f"../robots/{robot}/robot.json"}
        self.write(f"cells/{name}", json.dumps({"scene": {"robots": [manifest]}}))
        described = {"urdf": "arm.urdf", "visuals": [{"mesh": "meshes/link.glb"}]}
        self.write(f"robots/{robot}/robot.json", json.dumps(described))
        self.write(f"robots/{robot}/arm.urdf", "<robot/>")
        self.write(f"robots/{robot}/LICENSE", "terms")

    def pack(self) -> set[str]:
        notice = "`assets/robots/ur5e` and `assets/robots/other`"
        rp.copy_assets(self.root, self.out, notice)
        assets = self.out / "assets"
        return {f.relative_to(assets).as_posix() for f in assets.rglob("*") if f.is_file()}

    def test_every_cell_is_packed_with_its_robot(self) -> None:
        self.write("robots/ur5e/meshes/link.glb", "mesh")
        self.cell("other.json", "other")
        self.write("robots/other/meshes/link.glb", "not in git")
        self.cell("local.json", "unlicensed")
        # The cell is in git, the files of its robot are not.
        subprocess.run(["git", "add", "assets/cells/other.json"], cwd=self.root, check=True)
        packed = self.pack()
        for file in ["cells/other.json", *(f"robots/other/{f}" for f in ROBOT_FILES)]:
            self.assertIn(file, packed)
        self.assertNotIn("robots/other/meshes/link.glb", packed)
        self.assertNotIn("cells/local.json", packed, "not in git")

    def test_a_robot_without_a_licence_or_a_word_about_it_is_an_error(self) -> None:
        self.write("robots/ur5e/meshes/link.glb", "mesh")
        with self.assertRaisesRegex(rp.ReleaseError, "does not name `assets/robots/ur5e`"):
            rp.copy_assets(self.root, self.out, "nothing about it")
        for file in ["LICENSE", "robot.json"]:
            (self.root / "assets/robots/ur5e" / file).unlink()
            with self.assertRaisesRegex(rp.ReleaseError, rf"{file} is missing.*fetch_robot\.py ur5e"):
                self.pack()

    def test_the_licence_text_names_the_robot_of_every_cell(self) -> None:
        listed = subprocess.run(
            ["git", "ls-files", "assets/cells"], cwd=rp.ROOT, capture_output=True, check=True
        )
        cells = listed.stdout.decode().split()
        self.assertIn(f"assets/cells/{rp.BUILT_IN_CELL}", cells)
        notice = (rp.TEXTS / "data.md").read_text("utf-8")
        release = (rp.ROOT / ".github/workflows/release.yml").read_text("utf-8")
        in_git = "ur5e"
        for file in cells:
            cell = json.loads((rp.ROOT / file).read_text("utf-8"))
            robot = Path(cell["scene"]["robots"][0]["manifest"]).parent.name
            self.assertIn(f"`assets/robots/{robot}`", notice)
            if robot != in_git:
                self.assertIn(f"scripts/fetch_robot.py {robot}\n", release)

    def test_only_tracked_files_and_the_built_meshes_are_packed(self) -> None:
        self.write("robots/ur5e/meshes/link.glb", "mesh")
        self.write("robots/ur5e/meshes/other.glb", "not in robot.json")
        self.write("priors/local.json", "not in git")
        self.write("priors/learned/l1_clutter/a/local.json", "not in git")
        packed = {Path(f).name for f in self.pack()}
        self.assertIn("link.glb", packed)
        self.assertIn("file.json", packed)
        self.assertTrue(packed.isdisjoint({"local.json", "other.glb"}))

    def test_a_missing_mesh_is_an_error(self) -> None:
        with self.assertRaisesRegex(rp.ReleaseError, "link.glb"):
            self.pack()

    def test_no_checkout_holds_the_marker_of_a_package(self) -> None:
        self.assertFalse((rp.ROOT / rp.MARKER).exists())
        source = (rp.ROOT / "crates/vg-eval/src/install.rs").read_text("utf-8")
        self.assertIn(f'PACKAGE_MARKER: &str = "{rp.MARKER}"', source)


class Licences(unittest.TestCase):
    def test_the_accepted_licences_are_those_of_cargo_deny(self) -> None:
        about = tomllib.loads((rp.TEXTS / "about.toml").read_text("utf-8"))
        deny = tomllib.loads((rp.ROOT / "deny.toml").read_text("utf-8"))
        self.assertEqual(about["accepted"], deny["licenses"]["allow"])


if __name__ == "__main__":
    unittest.main()
