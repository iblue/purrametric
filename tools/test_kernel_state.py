"""Tests of the key that `kernel_state.sh` gives: cd tools && python3 -m unittest test_kernel_state

Every test runs a copy of the script in a small repository of its own, laid out as this one is.
"""

import pathlib
import shutil
import subprocess
import tempfile
import unittest

SCRIPT = pathlib.Path(__file__).with_name("kernel_state.sh")
TYPES = "app/packages/protocol/src/generated/Part.ts"
FILES = ["kernel/crates/a/src/lib.rs", "kernel/library/report.md", "tools/gate.sh", ".cargo/config.toml", TYPES,
         "app/packages/ui/src/icons.tsx", "doc/ui/icons.md", "desktop/src/main.rs", "README.md", ".github/a.yml"]


class KernelState(unittest.TestCase):
    def setUp(self):
        self.root = pathlib.Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, self.root)
        for file in FILES:
            self.write(file, "# as committed")
        shutil.copy(SCRIPT, self.root / "tools")
        self.write(".gitignore", "target/\n")
        self.git("init", "--quiet")
        self.git("add", "--all")
        self.git("-c", "user.name=test", "-c", "user.email=test", "commit", "--quiet", "--message", "all")
        self.committed = self.state()

    def write(self, file, text):
        path = self.root / file
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)

    def git(self, *arguments):
        return subprocess.run(["git", *arguments], cwd=self.root, check=True, capture_output=True, text=True).stdout

    def state(self):
        script = self.root / "tools" / SCRIPT.name
        return subprocess.run(["bash", script], check=True, capture_output=True, text=True).stdout

    def test_it_is_a_key_that_stays_while_nothing_changes(self):
        self.assertRegex(self.committed, r"\A[0-9a-f]{64}\n\Z")
        self.assertEqual(self.state(), self.committed)

    def test_what_the_checks_read_changes_it_committed_or_not(self):
        for file in ["kernel/crates/a/src/lib.rs", "kernel/library/report.md", "tools/gate.sh", ".cargo/config.toml",
                     TYPES, "kernel/crates/a/src/new.rs", "a-folder-nobody-knows/file"]:
            with self.subTest(file):
                self.write(file, "# changed")
                self.assertNotEqual(self.state(), self.committed)
                self.git("stash", "--include-untracked")
                self.assertEqual(self.state(), self.committed)
                self.git("stash", "drop")

    def test_a_file_that_is_gone_changes_it(self):
        (self.root / "kernel/crates/a/src/lib.rs").unlink()
        self.assertNotEqual(self.state(), self.committed)

    def test_what_the_checks_do_not_read_leaves_it(self):
        for file in ["app/packages/ui/src/icons.tsx", "app/new.ts", "doc/ui/icons.md", "desktop/src/main.rs",
                     "README.md", ".github/a.yml", "kernel/target/debug/a"]:
            with self.subTest(file):
                self.write(file, "# changed")
                self.assertEqual(self.state(), self.committed)

    def test_a_commit_of_what_was_checked_leaves_it_and_the_index_is_not_touched(self):
        self.write("kernel/crates/a/src/lib.rs", "changed")
        changed = self.state()
        self.assertEqual(self.git("diff", "--cached", "--name-only"), "")
        self.git("-c", "user.name=test", "-c", "user.email=test", "commit", "--quiet", "--all", "--message", "changed")
        self.assertEqual(self.state(), changed)


if __name__ == "__main__":
    unittest.main()
