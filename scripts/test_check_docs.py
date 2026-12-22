#!/usr/bin/env python3
"""Unit tests of the document check (``scripts/check_docs.py``).

Run: ``python3 -m unittest discover -s scripts -p 'test_*.py'`` (standard library only).
"""

from __future__ import annotations

import contextlib
import io
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parent))

import check_docs as docs  # noqa: E402


class ProcessNotes(unittest.TestCase):
    def test_finds_every_kind(self):
        for text, note in [
            ("fixed in H42.", "H42"),
            ("the filter (`F9`)", "F9"),
            ("open problem Q3a", "Q3a"),
            ("since milestone M2", "M2"),
            ("see SIM-0010", "SIM-0010"),
            ("after LIT-009", "LIT-009"),
            ("added in PR #5", "PR #5"),
            ("closed (#141)", "#141"),
            ("https://github.com/a/b/issues/7", "/issues/7"),
            ("measured 2026-12-22", "2026-12-22"),
            ("in Phase 4b", "Phase 4b"),
            ("the pre-H42 code", "H42"),
            ("H42-style", "H42"),
            ("the test `case_H42_corner`", "H42"),
            ("the M7-only path", "M7"),
            ("closed by #7", "#7"),
            ("see issue 77", "issue 77"),
            ("Issue #77 has the data", "Issue #77"),
            ("in pull request 5", "pull request 5"),
            ("since 2026/12/22", "2026/12/22"),
            ("since 22/12/2026", "22/12/2026"),
            ("measured on 22 December 2026", "22 December 2026"),
            ("measured on Dec 22, 2026", "Dec 22, 2026"),
            ("measured on 22 December", "22 December"),
        ]:
            with self.subTest(text=text):
                self.assertEqual(docs.process_notes(text), [note])

    def test_ignores_technical_names(self):
        for text in [
            "scenarios E0 to E6, G1, G7 and G8",
            "the study `l1_clutter`, L1",
            "Connectivity::C8",
            "a 12-core Apple M4 or M4 Pro",
            "Fresnel reflectance F0",
            "ADR 0012, EMVA 1288, UR5e, i.MX95",
            "colour #191919 and &#39;",
            "page 2026-1",
            "Chaumette and Hutchinson, 2006, and Hartley, December 2003",
            "rule `AGENTS.md` #1",
            "PE-Core-S/16, ViT-S/16, SAM2_L8",
            "a ratio of 3/4 and 1/2/3",
            "it may 3 times",
        ]:
            with self.subTest(text=text):
                self.assertEqual(docs.process_notes(text), [])


class RustComments(unittest.TestCase):
    def test_reads_comments_only(self):
        source = 'let h = "H42";\nlet x = 1; // see H42\n/// Doc of F7.\nlet u = "http://a/F9";\n'
        self.assertEqual(docs.rust_comment_notes(source), [(2, "H42"), (3, "F7")])

    def test_allowance_is_exact(self):
        counts, allowance = {"a": 3, "b": 1, "new": 1, "same": 2}, {"a": 2, "b": 4, "same": 2}
        over, below = docs.compare_with_allowance(counts, allowance)
        self.assertEqual([line.split(":")[0] for line in over], ["a", "new"])
        self.assertEqual([line.split(":")[0] for line in below], ["b"])
        self.assertIn("write 1 in RUST_ALLOWANCE", below[0])

    def run_main(self, allowed: int) -> tuple[int, str]:
        """Exit code and error output for a crate with one note and this allowance."""
        with tempfile.TemporaryDirectory() as root, contextlib.ExitStack() as stack:
            (Path(root) / "crates/a").mkdir(parents=True)
            (Path(root) / "crates/a/x.rs").write_text("// see H42\n", encoding="utf-8")
            stack.enter_context(mock.patch.object(docs, "ROOT", Path(root)))
            stack.enter_context(mock.patch.object(docs, "WORD_BUDGET", {}))
            stack.enter_context(mock.patch.object(docs, "RUST_ALLOWANCE", {"a": allowed}))
            stack.enter_context(
                mock.patch.object(docs, "repository_files", lambda: ["crates/a/x.rs"])
            )
            stack.enter_context(contextlib.redirect_stdout(io.StringIO()))
            errors = stack.enter_context(contextlib.redirect_stderr(io.StringIO()))
            return docs.main(), errors.getvalue()

    def test_check_fails_unless_the_allowance_is_exact(self):
        self.assertEqual(self.run_main(allowed=1), (0, ""))
        self.assertEqual(self.run_main(allowed=0)[0], 1)
        code, errors = self.run_main(allowed=2)
        self.assertEqual(code, 1)
        self.assertIn("a: 1 process notes in Rust comments, 2 allowed: write 1", errors)


class Links(unittest.TestCase):
    def test_skips_code(self):
        source = "[a](x.md) `[b](y.md)`\n```\n[c](z.md)\n```\n[d]: w.md\n<img src=\"p.png\">\n"
        self.assertEqual(docs.markdown_links(source), [(1, "x.md"), (5, "w.md"), (6, "p.png")])

    def test_reads_links_around_images_and_single_quotes(self):
        source = "[![alt](p.png)](a.md)\n<a href='b.md'>b</a>\n"
        self.assertEqual(docs.markdown_links(source), [(1, "p.png"), (1, "a.md"), (2, "b.md")])

    def test_reports_references_without_a_target(self):
        source = "[a][One] [b][two] [three][]\n`[c][four]`\n\n[one]: a.md\n"
        self.assertEqual(docs.undefined_references(source), [(1, "two"), (1, "three")])

    def test_relative_targets(self):
        self.assertTrue(docs.is_relative("../a.md#b"))
        for target in ["https://a.b", "mailto:a@b.c", "#top", "//cdn"]:
            self.assertFalse(docs.is_relative(target), target)

    def test_reports_missing_files_only(self):
        with tempfile.TemporaryDirectory() as root, mock.patch.object(docs, "ROOT", Path(root)):
            (Path(root) / "docs").mkdir()
            (Path(root) / "docs/a.md").write_text(
                "[ok](../b.md#x) [folder](../docs/) [bad](c.md)\n", encoding="utf-8"
            )
            (Path(root) / "b.md").write_text("b\n", encoding="utf-8")
            problems = docs.broken_links(["b.md", "docs/a.md"])
        self.assertEqual(problems, ["docs/a.md:1: broken link: c.md"])


class Budget(unittest.TestCase):
    def test_counts_words(self):
        with tempfile.TemporaryDirectory() as root, mock.patch.object(docs, "ROOT", Path(root)):
            (Path(root) / "a.md").write_text("one two three\n", encoding="utf-8")
            self.assertEqual(docs.budget_problems({"a.md": 3}), [])
            self.assertEqual(docs.budget_problems({"a.md": 2}), ["a.md: 3 words, budget 2"])


if __name__ == "__main__":
    unittest.main()
