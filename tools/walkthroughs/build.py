#!/usr/bin/env python3
"""Builds the documentation of the kernel into kernel/target/walkthroughs: the catalogs run, rust-analyzer resolves
every reference, and the pages are written from the recording, the source and the doc comments. Stops if a catalog
differs from the kernel or a link has no target. The pages open from the Debug tab of the app or from the disk.
"""

import os, pathlib, shutil, subprocess, sys

TOOLS = pathlib.Path(__file__).resolve().parent
ROOT = TOOLS.parent.parent
KERNEL = ROOT / 'kernel'
APP = ROOT / 'app'
OUT = KERNEL / 'target/walkthroughs'
WORK = KERNEL / 'target/walkthroughs-work'


def run(*command, cwd=ROOT, **options):
    """Runs a command and stops the build if it fails."""
    subprocess.run([str(c) for c in command], cwd=cwd, check=True, **options)


def script(name, *arguments):
    """Runs a script of the build."""
    run(sys.executable, TOOLS / name, *arguments)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    WORK.mkdir(parents=True, exist_ok=True)
    (OUT / 'fn').mkdir(exist_ok=True)
    (OUT / 'src').mkdir(exist_ok=True)
    run('cargo', 'build', '--release', '-p', 'pm-testing', '--bin', 'walkthrough', cwd=KERNEL)
    run(KERNEL / 'target/release/walkthrough', KERNEL, WORK / 'recording')
    with open(WORK / 'index.lsif', 'w') as index:
        run('rust-analyzer', 'lsif', '.', cwd=KERNEL, stdout=index, stderr=subprocess.DEVNULL)
    script('kernel_index.py', KERNEL, WORK / 'index.lsif', WORK / 'kernel.json')
    script('pack.py', KERNEL, WORK / 'recording', OUT, WORK / 'bundle.json')
    script('pages.py', KERNEL, WORK / 'kernel.json', WORK / 'bundle.json', OUT)
    shutil.copy(TOOLS / 'site.js', OUT)
    shutil.copy(TOOLS / 'site.css', OUT)
    run('npx', 'vite', 'build', '--config', TOOLS / 'three.config.mjs', cwd=APP, env={**os.environ, 'PM_DOCS_OUT': OUT})
    script('check.py', OUT)


main()
