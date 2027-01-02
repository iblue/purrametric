"""Tests of how `land.sh` lands changes: cd tools && python3 -m unittest test_land

Every test runs a copy of the script in a small repository of its own with a remote beside it. Its gate only notes that
it ran and ends with the status the test gives it.
"""

import fcntl
import os
import pathlib
import shutil
import subprocess
import tempfile
import unittest

SCRIPT = pathlib.Path(__file__).with_name("land.sh")
FILES = ["README.md", "doc/rules/a.md", "doc/image.svg", "app/README.md", "kernel/library/report.md", "kernel/a.rs"]


class Land(unittest.TestCase):
    def setUp(self):
        self.folder = pathlib.Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, self.folder)
        self.root = self.folder / "repository"
        self.gate_runs = self.folder / "gate-runs"
        # No package is installed: the gate of the tests needs none.
        programs = self.folder / "programs"
        programs.mkdir()
        self.script(programs / "npm", "exit 0")
        self.environment = {**os.environ, "PATH": f"{programs}:{os.environ['PATH']}", "GATE_STATUS": "0"}
        for who in ["AUTHOR", "COMMITTER"]:
            self.environment |= {f"GIT_{who}_NAME": "test", f"GIT_{who}_EMAIL": "test"}
        subprocess.run(["git", "init", "--quiet", "--bare", "--initial-branch=main", self.folder / "remote"], check=True)
        subprocess.run(["git", "init", "--quiet", "--initial-branch=main", self.root], check=True)
        self.git("remote", "add", "origin", str(self.folder / "remote"))
        (self.root / "tools").mkdir()
        shutil.copy(SCRIPT, self.root / "tools")
        self.script(self.root / "tools/gate.sh", f'echo ran >>"{self.gate_runs}"; exit "$GATE_STATUS"')
        for file in FILES:
            self.write(file, "first\n")
        self.commit()
        self.git("push", "--quiet", "origin", "main")
        self.git("checkout", "--quiet", "-b", "change")

    def script(self, path, body):
        path.write_text(f"#!/usr/bin/env bash\n{body}\n")
        path.chmod(0o755)

    def write(self, file, text):
        path = self.root / file
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(text)

    def git(self, *arguments):
        command = ["git", *arguments]
        return subprocess.run(command, cwd=self.root, env=self.environment, check=True, capture_output=True,
                              text=True).stdout.strip()

    def commit(self):
        self.git("add", "--all")
        self.git("commit", "--quiet", "--message", "a change")

    def land(self, **environment):
        command = ["bash", self.root / "tools/land.sh"]
        return subprocess.run(command, cwd=self.root, env=self.environment | environment, capture_output=True,
                              text=True, timeout=60)

    def on_main(self, file):
        self.git("fetch", "--quiet", "origin")
        return self.git("show", f"origin/main:{file}")

    def move_main(self, file, text):
        """Puts a change of a file on main of the remote, as another landing does."""
        self.git("checkout", "--quiet", "--detach", "origin/main")
        self.write(file, text)
        self.commit()
        self.git("push", "--quiet", "origin", "HEAD:main")
        self.git("checkout", "--quiet", "change")

    def test_documents_land_without_the_gate(self):
        self.write("README.md", "changed")
        self.write("doc/rules/a.md", "changed")
        self.write("doc/new.md", "new")
        self.commit()
        landed = self.land()
        self.assertEqual(landed.returncode, 0, landed.stderr)
        self.assertFalse(self.gate_runs.exists())
        self.assertEqual([self.on_main(file) for file in ["README.md", "doc/rules/a.md", "doc/new.md"]],
                         ["changed", "changed", "new"])
        self.assertEqual(self.git("rev-parse", "origin/main"), self.git("rev-parse", "HEAD"))
        self.assertEqual(self.git("for-each-ref", "refs/ready"), "")

    def test_any_other_file_takes_the_gate(self):
        for file in ["kernel/a.rs", "app/README.md", "kernel/library/report.md", "doc/image.svg"]:
            with self.subTest(file):
                self.gate_runs.unlink(missing_ok=True)
                self.write(file, "changed")
                self.write("doc/rules/a.md", f"changed beside {file}")
                self.commit()
                landed = self.land()
                self.assertEqual(landed.returncode, 0, landed.stderr)
                self.assertTrue(self.gate_runs.exists())
                self.assertEqual(self.on_main(file), "changed")

    def test_a_file_that_becomes_a_document_takes_the_gate(self):
        self.git("mv", "kernel/a.rs", "doc/a.md")
        self.commit()
        self.assertEqual(self.land(GATE_STATUS="1").returncode, 1)
        self.assertTrue(self.gate_runs.exists())
        self.assertEqual(self.on_main("kernel/a.rs"), "first")

    def test_an_earlier_commit_of_code_takes_the_gate(self):
        self.write("kernel/a.rs", "changed")
        self.commit()
        self.write("README.md", "changed")
        self.commit()
        self.assertEqual(self.land(GATE_STATUS="1").returncode, 1)
        self.assertEqual(self.on_main("README.md"), "first")

    def test_documents_are_merged_with_a_main_that_moved(self):
        self.write("README.md", "changed")
        self.commit()
        self.move_main("kernel/a.rs", "moved")
        landed = self.land()
        self.assertEqual(landed.returncode, 0, landed.stderr)
        self.assertFalse(self.gate_runs.exists())
        self.assertEqual([self.on_main("README.md"), self.on_main("kernel/a.rs")], ["changed", "moved"])
        self.git("merge-base", "--is-ancestor", "change", "origin/main")

    def test_documents_that_conflict_with_main_do_not_land(self):
        self.write("README.md", "changed")
        self.commit()
        self.move_main("README.md", "moved")
        landed = self.land()
        self.assertEqual(landed.returncode, 1)
        self.assertIn("conflicts with main", landed.stderr)
        self.assertEqual(self.on_main("README.md"), "moved")

    def test_documents_do_not_wait_for_the_landing_that_runs(self):
        self.write("README.md", "changed")
        self.commit()
        with open(self.root / ".git/landing.lock", "w") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            self.assertEqual(self.land().returncode, 0)
        self.assertEqual(self.on_main("README.md"), "changed")


if __name__ == "__main__":
    unittest.main()
