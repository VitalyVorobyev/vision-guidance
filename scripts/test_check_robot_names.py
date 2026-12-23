"""Tests of check_robot_names.py: a planted name of the robot, a link or a joint is found."""

import unittest

from check_robot_names import BUILT_IN, URDF, findings, main, names_of, pattern, without_tests

NAMES = names_of(URDF.read_text("utf-8"))
PATTERN = pattern(NAMES)


def found(text: str, path: str = "crates/vg-eval/src/runner.rs") -> list[str]:
    return findings({path: text}, PATTERN)


class PlantedNames(unittest.TestCase):
    def test_the_robot_its_links_and_its_joints(self):
        self.assertIn("shoulder_link", NAMES)
        self.assertIn("elbow_joint", NAMES)
        for line in [
            'const ID: &str = "ur5e";',
            "// Shadows of the UR5e arm.",
            "fn ur5e_model() {}",
            'let frame = format!("{robot}/tool0");',
            "/// Pose in `tool0`.",
            '    links.push("wrist_3_link");',
            'let q = joint("shoulder_pan_joint");',
            'let base = "base_link";',
            'let frame = format!("{robot}/flange");',
            "// The UR5 of the bench.",
            "<b>UR-5e</b>",
            'let id = "ur_5e";',
        ]:
            self.assertEqual(len(found(line)), 1, line)

    def test_every_link_and_joint_of_the_robot_but_the_ignored_ones(self):
        missed = {n for n in NAMES if not found(f'f("{n}");')}
        self.assertEqual(missed, {"world", "base"})

    def test_in_the_page_and_in_a_manifest(self):
        self.assertTrue(found("<b>UR5e cell</b>", "web/src/components/Toolbar.tsx"))
        self.assertTrue(found("<title>UR5e</title>", "web/index.html"))
        self.assertTrue(found('description = "UR5e"', "crates/vg-sim/Cargo.toml"))

    def test_the_place_is_named(self):
        self.assertTrue(found("\n\nlet a = tool0;")[0].startswith("crates/vg-eval/src/runner.rs:3:"))

    def test_code_after_a_test_module_is_searched(self):
        rust = '#[cfg(test)]\nmod tests {\n    const A: &str = "ur5e";\n}\n\nconst B: &str = "ur5e";\n'
        self.assertEqual([n for n, _ in without_tests(rust)], [5, 6])
        self.assertEqual(len(found(rust)), 1)
        for item in ["mod tests;", "use a::{\n    b,\n};", "pub(crate) mod tests {\n    x();\n}"]:
            self.assertEqual(len(found(f'#[cfg(test)]\n{item}\nlet a = "ur5e";')), 1, item)
        one_line = '#[cfg(test)] const A: &str = "ur5e";\nconst B: &str = "ur5e";\n'
        self.assertEqual([n for n, _ in without_tests(one_line)], [2])
        two_lines = '#[cfg(test)] mod a {\n    const A: &str = "ur5e";\n}\nconst B: &str = "ur5e";\n'
        self.assertEqual([n for n, _ in without_tests(two_lines)], [4])


class Allowed(unittest.TestCase):
    def test_names_of_frames_and_fields(self):
        for line in [
            "let base_se3_tool0 = model.tcp_pose(q);",
            "pub tool0_se3_plate: PoseMmDeg,",
            "let link = manifest.base_link.clone();",
            "// The camera on the robot's flange.",
            "/// `base` with another seed.",
            "let four5 = blur5(x);",
        ]:
            self.assertEqual(found(line), [], line)

    def test_tests_and_the_built_in_cell(self):
        for path in [
            BUILT_IN,
            "crates/vg-cli/tests/cell.rs",
            "crates/vg-sim/src/cell/tests.rs",
            "crates/vg-eval/benches/g7_hot_paths.rs",
            "web/src/lib/robotScene.test.ts",
            "web/src/types/__fixtures__/runResponse.g8.ts",
        ]:
            self.assertEqual(found('"ur5e"', path), [], path)

    def test_this_tree(self):
        self.assertEqual(main(), 0)


if __name__ == "__main__":
    unittest.main()
