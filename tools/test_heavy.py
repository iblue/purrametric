"""Tests of the turns that `heavy.sh` gives: cd tools && python3 -m unittest test_heavy

Every test runs a copy of the script that has lock files of its own, so that none takes the turn of a real job, with a
directory of settings of its own. A job of a test writes a line when it starts and one when it ends.
"""

import os
import pathlib
import shutil
import signal
import subprocess
import tempfile
import time
import unittest

SCRIPT = pathlib.Path(__file__).with_name("heavy.sh")
LOCK = "/tmp/purrametric-build.lock"
# How long a job of a test runs, in seconds: several times what the start of a job takes.
JOB = 0.6
# How long a test waits until a job has got as far as it can, in seconds: longer than the script waits between two
# looks.
SETTLED = 1.6


class Turns(unittest.TestCase):
    def setUp(self):
        self.dir = pathlib.Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, self.dir)
        text = SCRIPT.read_text()
        self.assertEqual(text.count(f"readonly LOCK={LOCK}\n"), 1)
        self.script = self.dir / "heavy.sh"
        self.script.write_text(text.replace(f"readonly LOCK={LOCK}\n", f"readonly LOCK={self.dir}/lock\n"))
        self.log = self.dir / "log"
        self.log.touch()

    def allow(self, text):
        """Writes the setting of the machine."""
        (self.dir / "purrametric").mkdir()
        (self.dir / "purrametric" / "heavy-jobs").write_text(text)

    def start(self, *arguments):
        """Starts the script without the limit of memory, which these tests do not look at."""
        environment = {k: v for k, v in os.environ.items() if k != "PURRAMETRIC_HEAVY_JOB"}
        return subprocess.Popen(
            ["bash", str(self.script), "--own-limits", *arguments],
            env={**environment, "XDG_CONFIG_HOME": str(self.dir)}, stderr=subprocess.DEVNULL)

    def job(self, name, *flags, seconds=JOB):
        """Starts a job that notes its start and its end under `name`."""
        note = f"printf '%s\\n' >>{self.log}"
        return self.start(*flags, "bash", "-c", f"{note} +{name}; sleep {seconds}; {note} -{name}")

    def noted(self):
        return self.log.read_text().split()

    def most_at_a_time(self):
        """The largest number of jobs that ran side by side."""
        running = most = 0
        for line in self.noted():
            running += 1 if line[0] == "+" else -1
            most = max(most, running)
        return most

    def test_one_job_runs_at_a_time_without_a_setting(self):
        for job in [self.job(name) for name in "abc"]:
            self.assertEqual(job.wait(), 0)
        self.assertEqual((len(self.noted()), self.most_at_a_time()), (6, 1))

    def test_as_many_jobs_run_at_a_time_as_the_machine_allows(self):
        self.allow("3\n")
        for job in [self.job(name, seconds=SETTLED) for name in "abcde"]:
            self.assertEqual(job.wait(), 0)
        self.assertEqual((len(self.noted()), self.most_at_a_time()), (10, 3))

    def test_a_job_alone_waits_for_the_others_and_no_later_one_passes_it(self):
        self.allow("3")
        jobs = [self.job("a", seconds=2 * SETTLED), self.job("b", seconds=2 * SETTLED)]
        time.sleep(SETTLED)
        jobs.append(self.job("alone", "--alone"))
        time.sleep(JOB)
        jobs.append(self.job("c"))
        for job in jobs:
            self.assertEqual(job.wait(), 0)
        self.assertEqual(self.noted()[4:], ["+alone", "-alone", "+c", "-c"])

    def test_a_lock_of_the_first_turn_counts_as_a_job(self):
        held = subprocess.Popen(["flock", str(self.dir / "lock"), "sleep", str(2 * SETTLED)])
        time.sleep(JOB)
        job = self.job("a")
        time.sleep(SETTLED)
        self.assertEqual(self.noted(), [])
        held.wait()
        self.assertEqual(job.wait(), 0)

    def test_a_job_within_a_job_runs_at_once(self):
        inner = f"XDG_CONFIG_HOME={self.dir} bash {self.script} --own-limits --alone true"
        self.assertEqual(self.start("--alone", "bash", "-c", inner).wait(10), 0)

    def test_the_status_of_the_command_is_that_of_the_script(self):
        self.assertEqual(self.start("bash", "-c", "exit 7").wait(), 7)

    def test_a_signal_ends_the_command_and_frees_its_turn(self):
        job = self.start("sleep", "60")
        time.sleep(JOB)
        job.send_signal(signal.SIGTERM)
        self.assertNotEqual(job.wait(10), 0)
        self.assertEqual(self.job("a").wait(10), 0)

    def test_a_process_left_behind_keeps_no_turn(self):
        self.assertEqual(self.start("bash", "-c", "sleep 20 >/dev/null 2>&1 &").wait(10), 0)
        self.assertEqual(self.job("a").wait(10), 0)

    def test_a_setting_that_is_no_number_of_jobs_is_refused(self):
        self.allow("many")
        self.assertEqual(self.start("true").wait(), 2)

    def test_a_job_waits_until_its_memory_is_free(self):
        beyond_any_machine = str(10**6)
        job = self.job("a", "--memory", beyond_any_machine)
        time.sleep(SETTLED)
        self.assertEqual(self.noted(), [])
        job.send_signal(signal.SIGTERM)
        job.wait(10)
        self.assertEqual(self.job("b", "--memory", "1").wait(10), 0)

    def test_a_memory_that_is_no_number_is_refused(self):
        for memory in ["much", "0", "true"]:
            self.assertEqual(self.start("--memory", memory, "true").wait(10), 2)

    def test_a_flag_it_does_not_know_is_refused(self):
        self.assertEqual(self.start("--else", "true").wait(), 2)


if __name__ == "__main__":
    unittest.main()
