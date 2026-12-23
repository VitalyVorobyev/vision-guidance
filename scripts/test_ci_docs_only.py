"""Tests of ci_docs_only.py: anything not known to be a document runs every CI job."""

import re
import subprocess
import unittest
from pathlib import Path

from ci_docs_only import DOCUMENTS, docs_only

ROOT = Path(__file__).resolve().parent.parent


def documents_named(rust: str) -> list[str]:
    """Documents that a string literal of ``rust`` ends with, comment lines aside.

    Whatever reads the file (``include_str!``, ``read_to_string``, ...) has to name it, on this
    line or the next. A path put together from separate literals is not found.
    """
    code = re.sub(r"^\s*//.*$", "", rust, flags=re.MULTILINE)
    paths = (re.sub(r"^[./]+", "", p) for p in re.findall(r'([\w./-]+)"', code))
    return [p for p in paths if DOCUMENTS.fullmatch(p)]


class DocsOnly(unittest.TestCase):
    def test_documents(self):
        self.assertTrue(
            docs_only(
                [
                    "README.md",
                    "docs/dev/adr/0015-simulation-loop-core.md",
                    "docs/dev/sim-memory.jsonl",
                    "docs/media/hero.webp",
                    "book/src/ch01-introduction.md",
                    "crates/vg-cli/README.md",
                    ".claude/agents/docs-editor.md",
                ]
            )
        )

    def test_one_other_path_is_enough(self):
        for path in [
            "crates/vg-eval/src/regression.rs",
            "crates/vg-eval/regression/baseline.json",
            "assets/workpieces/dome_fixture/README.md",
            "docs/research/measurements.json",
            "book/src/demos/runtime.js",
            "book/book.toml",
            "book/src/cell-file.md",
            ".github/workflows/ci.yml",
            "docs/tool.md.py",
            '"docs/quoted\\303\\251.md"',
            "Cargo.lock",
            "new-folder/note.md",
        ]:
            self.assertFalse(docs_only(["README.md", path]), path)

    def test_an_empty_change_runs_everything(self):
        self.assertFalse(docs_only([]))

    def test_documents_named_in_rust_are_found(self):
        for rust, document in [
            ('include_str!("../README.md")', "README.md"),
            ('include_str!(\n        "../../../docs/dev/status.md"\n    )', "docs/dev/status.md"),
            ('fs::read_to_string("../../docs/dev/status.md")', "docs/dev/status.md"),
            (
                'concat!(env!("CARGO_MANIFEST_DIR"), "/../../docs/dev/sim-memory.jsonl")',
                "docs/dev/sim-memory.jsonl",
            ),
        ]:
            self.assertEqual(documents_named(rust), [document], rust)
        for rust in [
            '    // see "docs/dev/status.md"',
            'include_str!("../regression/baseline.json")',
            'include_str!("../../../assets/workpieces/dome_fixture/README.md")',
        ]:
            self.assertEqual(documents_named(rust), [], rust)

    def test_no_rust_file_reads_a_document(self):
        files = subprocess.run(
            ["git", "ls-files", "-z", "--", "*.rs"],
            cwd=ROOT,
            capture_output=True,
            text=True,
            check=True,
        ).stdout.split("\0")[:-1]
        self.assertGreater(len(files), 100)
        found = {f: d for f in files if (d := documents_named((ROOT / f).read_text("utf-8")))}
        self.assertEqual(found, {})


if __name__ == "__main__":
    unittest.main()
