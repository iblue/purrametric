"""Tests of what `gate.sh` runs and what it skips: cd tools && python3 -m unittest test_gate

Every test runs a copy of the script in a repository of its own, where stand-ins take the place of the tools the steps
call: each notes that it ran, and fails if the repository holds a file `broken-<step>`.
"""

import os
import pathlib
import shutil
import subprocess
import tempfile
import unittest

TOOLS = pathlib.Path(__file__).parent

# The stand-in of a step: its name follows from how it is called.
STEP = """#!/usr/bin/env bash
case "$(basename "$0") $*" in
  *--version* | *-vV*) echo 1.0; exit ;;
  "cargo fmt"*) step=fmt ;;
  "cargo clippy"*) step=clippy ;;
  *wasm32*) step=dylint-wasm ;;
  "cargo dylint"*) step=dylint ;;
  build_kernel_tests*) step=build ;;
  kernel_tests*) step=kernel-tests ;;
  "npm run check") step=app-check ;;
  "npm run e2e") step=e2e ;;
esac
echo "$step" >>"$RAN"
if [[ -e $REPOSITORY/edits-$step ]]; then echo edited >>"$REPOSITORY/kernel/lib.rs"; fi
[[ ! -e $REPOSITORY/app/broken-$step && ! -e $REPOSITORY/kernel/broken-$step ]]
"""
# The stand-in of `systemd-run`, without a limit: it runs the command after its options.
LIMITED = """#!/usr/bin/env bash
while [[ $1 == -* ]]; do [[ $1 != -p ]] || shift; shift; done
exec "$@"
"""
ALL = ["app-check", "build", "clippy", "dylint", "dylint-wasm", "e2e", "fmt", "kernel-tests"]
WITHOUT_KERNEL = ["app-check", "build", "e2e"]


class Gate(unittest.TestCase):
    def setUp(self):
        self.dir = pathlib.Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, self.dir)
        self.root = self.dir / "repository"
        for folder in ["kernel", "app", "tools"]:
            (self.root / folder).mkdir(parents=True)
        (self.root / "app" / "icons.tsx").touch()
        (self.root / "kernel" / "lib.rs").touch()
        for script in ["gate.sh", "kernel_state.sh"]:
            shutil.copy(TOOLS / script, self.root / "tools")
        (self.dir / "bin").mkdir()
        for tool in ["cargo", "npm", "rustc", "gdb"]:
            self.stand_in(self.dir / "bin" / tool, STEP)
        self.stand_in(self.dir / "bin" / "systemd-run", LIMITED)
        for script in ["build_kernel_tests.sh", "kernel_tests.sh"]:
            self.stand_in(self.root / "tools" / script, STEP)
        for command in [["init"], ["add", "--all"],
                        ["-c", "user.name=test", "-c", "user.email=test", "commit", "--message", "all"]]:
            subprocess.run(["git", *command], cwd=self.root, check=True, capture_output=True)

    def stand_in(self, path, text):
        path.write_text(text)
        path.chmod(0o755)

    def gate(self, root=None):
        """Runs the gate; gives whether it passed and the steps that ran, by name."""
        root = root or self.root
        ran = self.dir / "ran"
        ran.write_text("")
        done = subprocess.run(
            ["bash", str(root / "tools" / "gate.sh")], capture_output=True, text=True,
            env={**os.environ, "PATH": f"{self.dir / 'bin'}:{os.environ['PATH']}", "PURRAMETRIC_HEAVY_JOB": "1",
                 "RAN": str(ran), "REPOSITORY": str(root)})
        return done.returncode == 0, sorted(ran.read_text().split())

    def test_a_kernel_that_passed_is_not_checked_again_while_only_the_app_changes(self):
        self.assertEqual(self.gate(), (True, ALL))
        (self.root / "app" / "icons.tsx").write_text("changed")
        self.assertEqual(self.gate(), (True, WITHOUT_KERNEL))

    def test_a_changed_kernel_is_checked_and_one_that_passed_before_is_known_again(self):
        self.gate()
        (self.root / "kernel" / "lib.rs").write_text("changed")
        self.assertEqual(self.gate(), (True, ALL))
        (self.root / "kernel" / "lib.rs").write_text("")
        self.assertEqual(self.gate(), (True, WITHOUT_KERNEL))

    def test_a_kernel_that_failed_a_check_is_checked_again(self):
        for step in ["fmt", "clippy", "dylint", "dylint-wasm", "build", "kernel-tests"]:
            with self.subTest(step):
                broken = self.root / "kernel" / f"broken-{step}"
                broken.touch()
                first, again = self.gate(), self.gate()
                self.assertFalse(first[0])
                self.assertEqual(again, first)
                broken.unlink()

    def test_a_kernel_that_passed_beside_a_failing_app_is_not_checked_again(self):
        broken = self.root / "app" / "broken-e2e"
        broken.touch()
        self.assertEqual(self.gate(), (False, ALL))
        self.assertEqual(self.gate(), (False, WITHOUT_KERNEL))
        broken.unlink()
        self.assertEqual(self.gate(), (True, WITHOUT_KERNEL))

    def test_a_kernel_that_changed_while_it_was_checked_did_not_pass(self):
        edits = self.root / "edits-clippy"
        edits.touch()
        self.assertEqual(self.gate(), (True, ALL))
        edits.unlink()
        self.assertEqual(self.gate(), (True, ALL))

    def test_what_passed_in_one_worktree_is_known_in_the_others(self):
        self.gate()
        other = self.dir / "other"
        subprocess.run(["git", "worktree", "add", str(other)], cwd=self.root, check=True, capture_output=True)
        self.assertEqual(self.gate(other), (True, WITHOUT_KERNEL))


if __name__ == "__main__":
    unittest.main()
