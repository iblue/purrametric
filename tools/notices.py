#!/usr/bin/env python3
"""Writes the licenses a package of the desktop app carries into one directory: the application's own, those of the
fonts, and the notices of every package of others that is part of the program of a target.

    python3 tools/notices.py --out desktop/gen/licenses/linux-x86_64 --triple x86_64-unknown-linux-gnu

The directory is made anew and holds

- `LICENSE.txt`: the license of the application;
- `fonts/`: the licenses of the bundled fonts;
- `third-party.txt`: the Rust crates and npm packages with their versions, licenses and addresses, every license text,
  once, with the packages it belongs to, and the notices of code of others adapted in the application's own;
- `rust-standard-library.html`: the notices of the standard library of Rust, as its toolchain carries them.

**Which packages:** the crates that the crate of the desktop app reaches for a target of `--triple` through normal
dependencies, without passing a procedural macro (it runs in the compiler and is not part of the program), and the npm
packages the page of the desktop app reaches through `dependencies`. Several `--triple` give the union, for a binary
that joins two processors.

**Which texts:** every license file a package ships, also below its root, where the sources of others it contains keep
theirs. A package may ship a part that a target does not use; its text is listed all the same. A package that ships
none gets the standard text of its license (`notices/licenses/<SPDX identifier>.txt` beside this tool) with its
authors, and the tool fails if it has none for that license. What a package contains of others without saying so is
added by `notices/additions/<package>.txt`. Code of others that the application's own code adapts belongs to no package;
each has its notice in `notices/adapted/<name>.txt`.

Needs cargo, and the installed npm packages (`npm ci` in `app/`).
"""

import argparse
import dataclasses
import json
import re
import shutil
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DESKTOP = ROOT / "desktop"
APP = ROOT / "app"
# The workspace package of the page of the desktop app, as the lock file of npm names it.
PAGE = "apps/desktop"
FONT_LICENSES = APP / "public" / "fonts" / "licenses"
STANDARD = Path(__file__).resolve().parent / "notices" / "licenses"
ADDITIONS = Path(__file__).resolve().parent / "notices" / "additions"
ADAPTED = Path(__file__).resolve().parent / "notices" / "adapted"

# The name of a license file: LICENSE, LICENCE-MIT, License.txt, UNLICENSE, COPYING, NOTICE, COPYRIGHT.
LICENSE_FILE = re.compile(r"(un)?licen[sc]e|copying|notice|copyright", re.IGNORECASE)
# Endings of source files, which may have such a name without being a license.
SOURCE_ENDINGS = {".rs", ".js", ".cjs", ".mjs", ".ts", ".json", ".c", ".h"}

RULE = "=" * 80

HEADER = """\
Third-party software in Purrametric

Purrametric contains the packages listed here, each under its own license. The texts of the licenses follow the list.
Where a package offers several licenses, any one of them applies. The source code of every package is available at
its address, also of those under the Mozilla Public License 2.0, which are used unchanged. A package may ship parts of
others that Purrametric does not contain; their texts are listed all the same. The notices of code of others that is
adapted in Purrametric's own code come last.

The notices of the standard library of Rust are in rust-standard-library.html, the licenses of the fonts in fonts/.
"""


@dataclasses.dataclass(frozen=True)
class Package:
    """A package of others: a crate or an npm package."""

    name: str
    version: str
    # The license as the package declares it, an SPDX expression or the older form with a slash.
    license: str
    authors: tuple
    # Where the package and its source code are found.
    address: str
    # The unpacked package.
    directory: Path

    def title(self):
        """The name with the version."""
        return f"{self.name} {self.version}"


def linked(metadata):
    """The crates of others in the program of the root crate of `metadata` (the output of `cargo metadata` for one
    target): those reached through normal dependencies without passing a procedural macro."""
    crates = {p["id"]: p for p in metadata["packages"]}
    nodes = {n["id"]: n for n in metadata["resolve"]["nodes"]}
    reached, open_ = set(), [metadata["resolve"]["root"]]
    while open_:
        crate = open_.pop()
        if crate in reached or any("proc-macro" in t["kind"] for t in crates[crate]["targets"]):
            continue
        reached.add(crate)
        open_ += [d["pkg"] for d in nodes[crate]["deps"] if any(k["kind"] is None for k in d["dep_kinds"])]
    # A crate without a source is one of this repository.
    return {
        Package(p["name"], p["version"], p["license"] or "", tuple(p["authors"]),
                f"https://crates.io/crates/{p['name']}/{p['version']}", Path(p["manifest_path"]).parent)
        for p in (crates[i] for i in reached) if p["source"] is not None
    }


def crates(triple):
    """The crates of others in the desktop app for a Rust target."""
    command = ["cargo", "metadata", "--format-version", "1", "--locked", "--filter-platform", triple]
    return linked(json.loads(subprocess.run(command, cwd=DESKTOP, check=True, stdout=subprocess.PIPE).stdout))


def npm_packages(lock, directory, page):
    """The npm packages of others that the workspace package `page` reaches through `dependencies`, by the contents
    `lock` of the lock file in `directory`."""
    entries = lock["packages"]

    def resolve(user, name):
        """The entry `name` means in the package at `user`: the nearest `node_modules` upward, as Node looks it up."""
        at = user
        while True:
            candidate = f"{at}/node_modules/{name}".lstrip("/")
            if candidate in entries:
                entry = entries[candidate]
                return entry["resolved"] if entry.get("link") else candidate
            if not at:
                raise SystemExit(f"notices: the lock file has no {name}, which {user} depends on")
            at = at.rpartition("/")[0]

    reached, open_ = set(), [page]
    while open_:
        path = open_.pop()
        if path not in reached:
            reached.add(path)
            open_ += [resolve(path, name) for name in entries[path].get("dependencies", {})]
    found = set()
    for path in reached:
        # A package outside of `node_modules` is one of this repository.
        if "node_modules/" in path:
            entry, name = entries[path], path.rpartition("node_modules/")[2]
            found.add(Package(name, entry["version"], entry.get("license", ""), (),
                              f"https://www.npmjs.com/package/{name}/v/{entry['version']}", directory / path))
    return found


def standard_text(package, standard=STANDARD):
    """The standard text of the license of a package that ships none, with its authors: of the alternatives the
    package offers the first this tool has a text for. Ends the tool if it has none."""
    for identifier in re.split(r"\s+OR\s+|/", package.license):
        text = standard / f"{identifier.strip()}.txt"
        if text.is_file():
            authors = ", ".join(package.authors) or f"the authors of {package.name}"
            return f"Copyright (c) {authors}\n\n{text.read_text(encoding='utf-8')}"
    raise SystemExit(f"notices: {package.title()} ships no license text, and there is no standard text of its "
                     f"license '{package.license}' in {standard}")


def texts(package, standard=STANDARD, additions=ADDITIONS):
    """The license texts of a package, its own before those of what it contains."""
    if not package.directory.is_dir():
        raise SystemExit(f"notices: {package.title()} is not in {package.directory}")
    files = sorted((f for f in package.directory.rglob("*")
                    if LICENSE_FILE.match(f.name) and f.suffix.lower() not in SOURCE_ENDINGS and f.is_file()
                    and "node_modules" not in f.relative_to(package.directory).parts),
                   key=lambda f: (len(f.relative_to(package.directory).parts), f.as_posix()))
    found = [f.read_text(encoding="utf-8", errors="replace") for f in files]
    if not any(f.parent == package.directory for f in files):
        found.insert(0, standard_text(package, standard))
    addition = additions / f"{package.name}.txt"
    if addition.is_file():
        found.append(addition.read_text(encoding="utf-8"))
    return found


def block(title, text):
    """The lines of a text under its title, between rules."""
    return ["", RULE, title, RULE, "", "\n".join(line.rstrip() for line in text.strip("\r\n").splitlines())]


def render(packages, standard=STANDARD, additions=ADDITIONS, adapted=ADAPTED):
    """The contents of `third-party.txt`: the packages by name, then every text once with its packages, then the
    notices of adapted code by the names of their files. Texts of packages that differ only in their white space are
    one text."""
    ordered = sorted(packages, key=lambda p: (p.name.lower(), p.version, p.address))
    shared = {}
    for package in ordered:
        for text in texts(package, standard, additions):
            _, users = shared.setdefault(" ".join(text.split()), (text, []))
            if package.title() not in users:
                users.append(package.title())
    parts = [HEADER, RULE, ""]
    parts += [f"{p.title()}\n    {p.license}\n    {p.address}" for p in ordered]
    for text, users in shared.values():
        parts += block("License text of " + ", ".join(users), text)
    for notice in sorted(adapted.glob("*.txt")):
        parts += block(f"Adapted code: {notice.stem}", notice.read_text(encoding="utf-8"))
    return "\n".join(parts) + "\n"


def standard_library_notices():
    """The file with the notices of the standard library in the toolchain that builds the desktop app."""
    sysroot = subprocess.run(["rustc", "--print", "sysroot"], cwd=DESKTOP, check=True, stdout=subprocess.PIPE,
                             encoding="utf-8").stdout.strip()
    return Path(sysroot) / "share" / "doc" / "rust" / "COPYRIGHT-library.html"


def main():
    parser = argparse.ArgumentParser(description="Writes the licenses a package of the desktop app carries.")
    parser.add_argument("--out", type=Path, required=True, help="the directory to write, which is made anew")
    parser.add_argument("--triple", action="append", required=True, help="a Rust target of the program; repeatable")
    arguments = parser.parse_args()

    lock = json.loads((APP / "package-lock.json").read_text(encoding="utf-8"))
    packages = npm_packages(lock, APP, PAGE).union(*(crates(triple) for triple in arguments.triple))
    contents = render(packages)

    out = arguments.out
    if out.exists():
        shutil.rmtree(out)
    out.mkdir(parents=True)
    shutil.copyfile(ROOT / "LICENSE", out / "LICENSE.txt")
    shutil.copytree(FONT_LICENSES, out / "fonts")
    (out / "third-party.txt").write_text(contents, encoding="utf-8", newline="\n")
    shutil.copyfile(standard_library_notices(), out / "rust-standard-library.html")
    print(f"notices: {len(packages)} packages in {out}")


if __name__ == "__main__":
    main()
