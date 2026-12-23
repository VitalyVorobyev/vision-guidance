"""Tests of fetch_robot.py."""

import sys
import tempfile
import unittest
from pathlib import Path

from fetch_robot import FILES, fetch, output, robots_folder


class FetchRobot(unittest.TestCase):
    def test_the_folder_of_the_checkout(self):
        path = "/cargo/etendue/d95ad19/crates/etendue-scene/Cargo.toml"
        metadata = {"packages": [{"name": "etendue-scene", "manifest_path": path}]}
        self.assertEqual(robots_folder(metadata), Path("/cargo/etendue/d95ad19/assets/robots"))

    def test_copies_the_files_with_the_licence_and_refuses_an_unknown_robot(self):
        with tempfile.TemporaryDirectory() as folder:
            robots, assets = Path(folder, "robots"), Path(folder, "assets")
            (robots / "arm").mkdir(parents=True)
            for name in FILES:
                (robots / "arm" / name).write_text(name)
            target = fetch(robots, "arm", assets)
            self.assertEqual(sorted(p.name for p in target.iterdir()), sorted(FILES))
            with self.assertRaisesRegex(SystemExit, "it has arm"):
                fetch(robots, "leg", assets)

    def test_a_failing_command_ends_with_its_message_and_one_sentence(self):
        fails = [sys.executable, "-c", "import sys; sys.exit('no lock file')"]
        with self.assertRaisesRegex(SystemExit, "(?s)^no lock file\n.*nothing was copied$"):
            output(fails)
        with self.assertRaisesRegex(SystemExit, "`no-such-cargo` was not found"):
            output(["no-such-cargo"])


if __name__ == "__main__":
    unittest.main()
