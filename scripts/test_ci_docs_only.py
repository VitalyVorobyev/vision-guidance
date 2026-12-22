"""Tests of ci_docs_only.py: anything not known to be a document runs every CI job."""

import subprocess
import unittest
from pathlib import Path

from ci_docs_only import docs_only

ROOT = Path(__file__).resolve().parent.parent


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
            ".github/workflows/ci.yml",
            "docs/tool.md.py",
            '"docs/quoted\\303\\251.md"',
            "Cargo.lock",
            "new-folder/note.md",
        ]:
            self.assertFalse(docs_only(["README.md", path]), path)

    def test_an_empty_change_runs_everything(self):
        self.assertFalse(docs_only([]))

    def test_no_rust_file_embeds_a_document(self):
        out = subprocess.run(
            ["git", "grep", "-nE", r"include_(str|bytes)!\([^)]*(\.md\"|docs/)", "--", "*.rs"],
            cwd=ROOT,
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(out.returncode, 1, out.stdout + out.stderr)


if __name__ == "__main__":
    unittest.main()
