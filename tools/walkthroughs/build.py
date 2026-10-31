#!/usr/bin/env python3
"""Builds the documentation of the kernel into kernel/target/walkthroughs: the catalogs run, rust-analyzer resolves
every reference, and the pages are written from the recording, the source and the doc comments. A stop that does not
give what its catalog says is a verdict the pages show at the stop, and the build reports it at its end; the build stops
only if the recording itself breaks down or a link has no target. The pages open from the Debug tab of the app or
from the disk.

A stage whose inputs have not changed is not repeated, and that is decided by their content, not by their dates:

- The binary and the stops of the catalogs depend on the code without comments, so that writing documentation runs
  nothing. A stop runs again if the code, the parts or its own lines in the catalog or its snapshot change.
- The semantic index depends on the exact text of the source, as it names lines.
- Pages and everything else are cheap and always written.

Decision: the keys live in the work directory, and deleting kernel/target/walkthroughs-work rebuilds everything.
Rejected: a build system, which would have to be told the same inputs and is one more dependency; the dates of the
files, which change with every checkout.
"""

import hashlib, os, pathlib, re, shutil, subprocess, sys

from rust_source import code_text

TOOLS = pathlib.Path(__file__).resolve().parent
ROOT = TOOLS.parent.parent
KERNEL = ROOT / 'kernel'
APP = ROOT / 'app'
OUT = KERNEL / 'target/walkthroughs'
WORK = KERNEL / 'target/walkthroughs-work'
BINARY = KERNEL / 'target/release/walkthrough'
DEP_INFO = BINARY.with_suffix('.d')
BUILD_FILES = [KERNEL / 'Cargo.toml', KERNEL / 'Cargo.lock', ROOT / 'rust-toolchain.toml']
PARTS = KERNEL / 'parts'
SNAPSHOT_SUFFIX = '.snap.json'


def run(*command, cwd=ROOT, **options):
    """Runs a command and stops the build if it fails."""
    subprocess.run([str(c) for c in command], cwd=cwd, check=True, **options)


def script(name, *arguments):
    """Runs a script of the build."""
    run(sys.executable, TOOLS / name, *arguments)


def digest(named):
    """The hash of (name, content) pairs: of their content and of which files they are."""
    h = hashlib.sha256()
    for name, content in named:
        h.update(f'{name}\0{len(content)}\0'.encode())
        h.update(content)
    return h.hexdigest()


def contents(paths):
    """Every path that exists with its bytes, in an order that does not depend on the file system."""
    return [(str(p.relative_to(ROOT)), p.read_bytes()) for p in sorted(paths) if p.exists()]


def compiled_sources():
    """The files the binary was compiled from, as the compiler listed them; none before the first build. A file added
    to it is named by a `mod` in one that is listed, so the change of the list shows in the code."""
    if not DEP_INFO.exists():
        return []
    _, _, listed = DEP_INFO.read_text().split('\n')[0].partition(': ')
    return [pathlib.Path(p.replace('\\ ', ' ')) for p in re.split(r'(?<!\\) ', listed.strip())]


def code_key():
    """What decides the binary and the runs of the catalogs: the code without comments, how it is built, the parts."""
    code = [(n, code_text(c.decode()).encode() if n.endswith('.rs') else c) for n, c in contents(compiled_sources())]
    parts = [p for p in PARTS.rglob('*') if p.is_file() and not p.name.endswith(SNAPSHOT_SUFFIX)]
    return digest(code + contents(BUILD_FILES) + contents(parts))


def source_key():
    """What decides the semantic index: the exact text of every source and manifest of the kernel."""
    crates = KERNEL / 'crates'
    return digest(contents([*crates.rglob('*.rs'), *crates.rglob('Cargo.toml'), *BUILD_FILES]))


def once(name, key, work, *outputs):
    """Does `work` unless it was done for `key` and its outputs exist. A failed attempt leaves no key behind."""
    stamp = WORK / f'{name}.key'
    if stamp.exists() and stamp.read_text() == key and all(o.exists() for o in outputs):
        print(f'{name}: unchanged')
        return
    stamp.unlink(missing_ok=True)
    work()
    stamp.write_text(key)


def record():
    """Runs the catalogs and returns whether every stop passed. The recording ends with status 1 if a stop gives
    something else than its catalog says, two runs of a stop differ, a step changed and is not approved, or an error is
    uncovered: verdicts, which the pages show at the stop (✗ with what was expected), so the build goes on. Any other
    status means the recording itself broke down, and the build stops."""
    result = subprocess.run(
        [str(BINARY), str(KERNEL), str(WORK / 'recording')],
        cwd=ROOT,
        env={**os.environ, 'WALKTHROUGH_CODE': code_key()},
    )
    if result.returncode not in (0, 1):
        sys.exit(f'the recording broke down with status {result.returncode}')
    return result.returncode == 0


def semantic_index():
    """Lets rust-analyzer resolve every reference of the kernel."""
    with open(WORK / 'index.lsif', 'w') as index:
        run('rust-analyzer', 'lsif', '.', cwd=KERNEL, stdout=index, stderr=subprocess.DEVNULL)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    WORK.mkdir(parents=True, exist_ok=True)
    (OUT / 'fn').mkdir(exist_ok=True)
    (OUT / 'src').mkdir(exist_ok=True)
    build = lambda: run('cargo', 'build', '--release', '-p', 'pm-testing', '--bin', 'walkthrough', cwd=KERNEL)
    once('binary', code_key(), build, BINARY, DEP_INFO)
    passed = record()
    source = source_key()
    once('lsif', source, semantic_index, WORK / 'index.lsif')
    indexer = digest(contents([TOOLS / 'kernel_index.py', TOOLS / 'rust_source.py']))
    index = lambda: script('kernel_index.py', KERNEL, WORK / 'index.lsif', WORK / 'kernel.json')
    once('kernel-index', source + indexer, index, WORK / 'kernel.json')
    script('pack.py', KERNEL, WORK / 'recording', OUT, WORK / 'bundle.json')
    script('pages.py', KERNEL, WORK / 'kernel.json', WORK / 'bundle.json', OUT)
    shutil.copy(TOOLS / 'site.js', OUT)
    shutil.copy(TOOLS / 'site.css', OUT)
    run('npx', 'vite', 'build', '--config', TOOLS / 'three.config.mjs', cwd=APP, env={**os.environ, 'PM_DOCS_OUT': OUT})
    script('check.py', OUT)
    if not passed:
        print('NOT EVERY STOP PASSED: the pages show each such stop with ✗ and what its catalog expects (see above)')


main()
