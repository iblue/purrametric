#!/usr/bin/env python3
"""Measures how many part files of the earlier application open in this application as the parts they were.

Every file of a set goes through three stages; the first two ask the kernel of the earlier application (the
WebAssembly module the application ships, `app/public/earlier/kernel.wasm`, run by Node) and are kept in a cache,
because that kernel takes up to half an hour for a file:

1. located: the earlier kernel adds where the references of the file resolve to, as the page does when the file is
   opened;
2. measured by the earlier kernel: the errors of its regeneration, the volume and area of the solid, the area of the
   display mesh of each sheet;
3. translated by this kernel (`pm-testing translate-fwpart --measure`) and measured the same way.

A file counts where the earlier kernel builds it: its regeneration there has no failed feature. Such a file is `ok`
if its translation reaches its end with every feature built and the part has the volume the earlier kernel gave it
within `VOLUME_TOLERANCE` (a part without a solid: the area of its sheets within `SHEET_AREA_TOLERANCE`). An assembly
is measured by the same rule: its translation reaches its end, and that of every part in it, and the sum of the
volumes of the solids of its components at their placements agrees with the volume of the earlier kernel, whose
solid of an assembly holds the bodies of all components. A file whose measure by the earlier kernel an independent
kernel disproves (`fwpart_compat/disproved.json` beside this tool: the feature at which the earlier kernel errs, what
the independent measurement measures of the whole part, and the evidence) is `disproved` where this kernel measures what
the independent one does within the same tolerance, counted apart from `ok`. The goal is met when every file that
counts is `ok` or `disproved`; the tool exits with 0 then and with 1 otherwise.

    python3 tools/fwpart_compat.py --corpus /path/to/cad --folder downloads=/path/to/Downloads --earlier
    python3 tools/fwpart_compat.py                      # the sets of the last run, from the cache alone
    python3 tools/fwpart_compat.py --causes             # and what ends the translations, by cause
    python3 tools/fwpart_compat.py --list --only spring # the files that are not ok, of those named like this
    python3 tools/fwpart_compat.py --type hole --list   # of the files with a feature of this old type

`--corpus` names a git checkout whose tracked `.fwpart` files are the set `corpus`; `--folder name=dir` a folder whose
`.fwpart` files, down to `FOLDER_DEPTH` levels, are the set `name`. Both are remembered in the cache. Without
`--earlier` the earlier kernel is never started, and a file it has not located or measured yet is reported as such.
`--build` builds the translator first; otherwise `kernel/target/debug/pm-testing` of this checkout is taken, or
`--binary`. Every process the tool starts runs under the memory limit of the project.

`--json` writes the verdicts together with what they were measured with: the commit of this checkout and whether its
tree had changes, the translator and the hash of its file, and the module of the earlier kernel whose cache was read.
`--baseline` compares the verdicts of this run file by file with those of such a file, for the files of this run that
it holds: the files that are `ok` now and were not (gained), those that were `ok` and are not (lost), and those that
are not `ok` either way but end otherwise (another verdict, or a stop at another feature or by another cause). With
`--baseline` the exit code says whether a file is lost: 0 if none is, 1 if one is, so that a landing can refuse a
change that loses a file the baseline builds.

    python3 tools/fwpart_compat.py --jobs 8 --json now.json --baseline main.json
    python3 tools/fwpart_compat.py --only tube --baseline main.json   # the files of one family, during the work

`--diverge` finds where one part file (the one file `--set` and `--only` leave) parts from the earlier kernel: both
kernels build the file up to each feature that is no sketch, as the rollback bar of the earlier application stops its
regeneration there (`rollback`, the number of features built), and the volumes, or the areas of the sheets, are
compared by the rule of the verdict. It prints a line per prefix up to the first that differs or that this kernel does
not build: the earliest divergence. A stop beyond the rollback belongs only to prefixes that include that feature.
Each line also gives the changes in solid volume and sheet area separately, so a feature can be compared even
when its contribution to the whole part is small. A prefix may differ where the part does not (a tool through all,
whose length is arbitrary in both kernels, deleted by the trim after it): `--every` goes on through every prefix
this kernel builds.
The measures of the earlier kernel are kept in the cache per prefix.

    python3 tools/fwpart_compat.py --only fillet-large-round-through-boss --diverge
"""

import argparse
import concurrent.futures
import hashlib
import json
import os
import re
import subprocess
import sys
import tempfile
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
MODULE = ROOT / "app" / "public" / "earlier" / "kernel.wasm"
EARLIER = Path(__file__).resolve().parent / "fwpart_compat" / "earlier.mjs"
DISPROVED = Path(__file__).resolve().parent / "fwpart_compat" / "disproved.json"
DEFAULT_CACHE = Path.home() / ".cache" / "purrametric" / "fwpart-compat"
DEFAULT_BINARY = ROOT / "kernel" / "target" / "debug" / "pm-testing"

# The relative difference of the volumes of a part in the two kernels up to which they count as one part. The two
# kernels compute a fill or a freeform face by different methods, which moves the volume of such a part by up to
# about one percent; parts of analytic faces agree to eight digits.
VOLUME_TOLERANCE = 0.01
# The same for the area of the sheets of a part without a solid. The earlier kernel gives the area of its display
# mesh, which lies below the area of the sheet by what the chords cut off, so the bound is twice that of the volume.
SHEET_AREA_TOLERANCE = 0.02
MET = ("ok", "disproved")
# Below this relative difference two parts are the same part to the digits the integrals carry.
EXACT = 1e-6
# How many levels of folders below a folder set are searched.
FOLDER_DEPTH = 3
# The memory limit of a process that does not compile, and of one that does (the rule of the project).
MEMORY_LIMIT = "6G"
# The memory limit of one translation: the parts of the sets take well under a gigabyte to translate and measure, and
# a translation that grows past this has run away; several of them run side by side (`--jobs`, and several checkouts
# measuring at once), so the limit of the project for one process would let them exhaust the machine.
TRANSLATE_MEMORY_LIMIT = "3G"
BUILD_MEMORY_LIMIT = "8G"
# The seconds the earlier kernel gets for one file; its slowest files of the sets at hand take half an hour.
EARLIER_TIMEOUT = 7200
# The seconds this kernel gets to translate one file.
TRANSLATE_TIMEOUT = 600
# The threads of the kernel's pool one translation gets: the files are what runs side by side.
THREADS_PER_FILE = 1
# The exit code of `timeout` for a process it ended.
TIMED_OUT = 124

STOP = re.compile(r"^(?:the part (.*?) )?stops at feature (\d+) of (\d+) \(([^)]*)\): (.*)$")


def limited(limit, seconds, command):
    """`command` under the memory limit `limit`, ended after `seconds`."""
    scope = ["systemd-run", "--user", "--scope", "-q", "-p", f"MemoryMax={limit}"]
    return scope + ["timeout", str(seconds)] + [str(c) for c in command]


def module_id():
    """The first digits of the hash of the module of the earlier kernel: what the cache is kept for."""
    return hashlib.sha256(MODULE.read_bytes()).hexdigest()[:12]


def files_of(kind, root):
    """The part files of a set, relative to its root: the tracked ones of a checkout, or those below a folder."""
    root = Path(root).expanduser()
    if kind == "tracked":
        listed = subprocess.run(["git", "-C", str(root), "ls-files", "-z"], capture_output=True, text=True, check=True)
        return sorted(name for name in listed.stdout.split("\0") if name.lower().endswith(".fwpart"))
    found = []
    for folder, folders, names in os.walk(root):
        depth = len(Path(folder).relative_to(root).parts)
        if depth >= FOLDER_DEPTH - 1:
            folders[:] = []
        found.extend(str(Path(folder, n).relative_to(root)) for n in names if n.lower().endswith(".fwpart"))
    return sorted(found)


class Cache:
    """Where the located files and the measures of the earlier kernel are kept, per module of that kernel."""

    def __init__(self, directory):
        self.directory = Path(directory)
        self.of_module = self.directory / module_id()
        self.sets_file = self.directory / "sets.json"

    def sets(self):
        return json.loads(self.sets_file.read_text()) if self.sets_file.exists() else {}

    def remember(self, sets):
        self.directory.mkdir(parents=True, exist_ok=True)
        self.sets_file.write_text(json.dumps(sets, indent=2) + "\n")

    def located(self, name, file):
        return self.of_module / "located" / name / file

    def not_located(self, name, file):
        return self.of_module / "located" / name / (file + ".failed.json")

    def earlier(self, name, file):
        return self.of_module / "earlier" / name / (file + ".json")

    def earlier_prefix(self, name, file, built):
        return self.of_module / "prefixes" / name / file / f"{built}.json"


def locate(cache, name, root, file):
    """Lets the earlier kernel locate `file` unless the cache has it or its failure."""
    target, failed = cache.located(name, file), cache.not_located(name, file)
    if target.exists() or failed.exists():
        return
    target.parent.mkdir(parents=True, exist_ok=True)
    command = ["node", EARLIER, MODULE, "locate", Path(root).expanduser() / file, target]
    done = subprocess.run(limited(MEMORY_LIMIT, EARLIER_TIMEOUT, command), capture_output=True, text=True)
    if done.returncode != 0:
        target.unlink(missing_ok=True)
        reason = "timeout" if done.returncode == TIMED_OUT else done.stderr.strip()[:300]
        failed.write_text(json.dumps({"reason": reason}) + "\n")


def measure_earlier(cache, name, root, file):
    """Lets the earlier kernel measure `file` unless the cache has its measure."""
    target = cache.earlier(name, file)
    if target.exists():
        return
    target.parent.mkdir(parents=True, exist_ok=True)
    command = ["node", EARLIER, MODULE, "measure", Path(root).expanduser() / file]
    done = subprocess.run(limited(MEMORY_LIMIT, EARLIER_TIMEOUT, command), capture_output=True, text=True)
    try:
        measured = json.loads(done.stdout.strip().splitlines()[-1])
    except (IndexError, json.JSONDecodeError):
        reason = "timeout" if done.returncode == TIMED_OUT else (done.stderr or done.stdout).strip()[:300]
        measured = {"ok": False, "error": reason}
    target.write_text(json.dumps(measured) + "\n")


def translate(binary, located):
    """What this kernel makes of the located file: whether it reached its end, where it stopped, what it measures.

    The translation runs on one thread of the kernel's pool (`RAYON_NUM_THREADS`): the files run side by side
    (`--jobs`), and the results do not depend on the number of threads."""
    command = [binary, "translate-fwpart", "--measure", located]
    environment = dict(os.environ, RAYON_NUM_THREADS=str(THREADS_PER_FILE))
    done = subprocess.run(limited(TRANSLATE_MEMORY_LIMIT, TRANSLATE_TIMEOUT, command), stdout=subprocess.DEVNULL,
                          stderr=subprocess.PIPE, text=True, env=environment)
    stops, notes, measure = [], [], None
    for line in done.stderr.strip().splitlines():
        stop = STOP.match(line)
        if stop:
            stops.append({"part": stop.group(1), "position": int(stop.group(2)), "total": int(stop.group(3)),
                          "id": stop.group(4), "cause": stop.group(5)})
        elif line.startswith("measure {"):
            measure = json.loads(line[len("measure "):])
        else:
            notes.append(line)
    if done.returncode == TIMED_OUT:
        outcome = "timeout"
    elif stops:
        outcome = "stops"
    elif done.returncode == 0:
        outcome = "complete"
    else:
        outcome = "refused"
    return {"outcome": outcome, "stops": stops, "notes": notes, "measure": measure}


def relative(a, b):
    """The difference of two sizes relative to the larger; 0 for two of 0."""
    largest = max(abs(a), abs(b))
    return 0.0 if largest == 0 else abs(a - b) / largest


def cause_class(cause):
    """What kind of thing ended a translation, from the text of its stop."""
    if cause.startswith("not translated: Unsupported"):
        return "no counterpart"
    if cause.startswith("not translated: Unresolved"):
        return "a reference does not resolve"
    if cause.startswith("not translated: Malformed"):
        return "malformed"
    if "Internal(BugReport" in cause:
        return "a bug of this kernel"
    return "a feature of this kernel fails"


def cause_group(cause):
    """The text of a stop without what differs from file to file: its numbers, points and names of objects."""
    cause = re.sub(r"Vec3 \{[^}]*\}", "P", cause)
    cause = re.sub(r"\b(EdgeId|FaceId|BodyId|VertexId)\(\d+\)", r"\1", cause)
    cause = re.sub(r"-?\d+\.\d+(e-?\d+)?", "N", cause)
    cause = re.sub(r"\b([A-Z][A-Za-z]+) \d+\b", r"\1", cause)
    cause = re.sub(r"objects: \[.*", "…", cause)
    return cause[:140]


def _sheet_area(earlier):
    """Total area of the earlier kernel's sheet meshes, zero where the part has no sheets."""
    return sum(sheet["meshArea"] or 0.0 for sheet in earlier.get("sheets", []))


def compared(earlier, measure):
    """How the part of this kernel measures against that of the earlier kernel: the verdict and the difference."""
    old_volume, new_volume = earlier.get("volume") or 0.0, measure["solids"]["volume"] or 0.0
    if old_volume or new_volume:
        difference = relative(old_volume, new_volume)
        return ("same" if difference <= VOLUME_TOLERANCE else "differs"), difference
    old_area = _sheet_area(earlier)
    difference = relative(old_area, measure["sheets"]["area"])
    return ("same" if difference <= SHEET_AREA_TOLERANCE else "differs"), difference


def disproved():
    """The parts whose measure by the earlier kernel an independent measurement disproves (`DISPROVED`), by set and file:
    per part the feature at which the earlier kernel errs, the volume (or the area of the sheets) the independent
    kernel measures of the whole part, and the evidence."""
    entries = json.loads(DISPROVED.read_text()) if DISPROVED.exists() else []
    return {(e["set"], e["file"]): e for e in entries}


def judge(cache, name, file, binary):
    """The verdict on one file: whether it counts, and how its translation stands against the earlier part."""
    row = {"set": name, "file": file, "counts": None, "verdict": None, "detail": "", "difference": None}
    located, earlier_file = cache.located(name, file), cache.earlier(name, file)
    earlier = json.loads(earlier_file.read_text()) if earlier_file.exists() else None
    if earlier is not None:
        row["counts"] = bool(earlier.get("ok")) and not earlier.get("errors")
        row["earlier_errors"] = earlier.get("errors", [earlier.get("error")])
    if not located.exists():
        failed = cache.not_located(name, file)
        reason = json.loads(failed.read_text())["reason"] if failed.exists() else "not asked yet"
        row.update(verdict="not located", detail=reason)
        return row
    document = json.loads(located.read_text())
    row["kind"] = document.get("kind", "part")
    row["types"] = sorted({f.get("type") for f in document.get("features", []) if isinstance(f, dict)})
    translated = translate(binary, located)
    row["notes"] = translated["notes"][:20]
    if translated["outcome"] != "complete":
        stops = translated["stops"]
        row["verdict"] = translated["outcome"]
        row["detail"] = stops[0]["cause"] if stops else " | ".join(translated["notes"])[:300]
        if stops:
            row["stop"] = stops[0]
            row["stops"] = len(stops)
        return row
    if translated["measure"] is None:
        row.update(verdict="not measurable", detail=" | ".join(n for n in translated["notes"] if "measure" in n)[:300])
        return row
    if earlier is None or not earlier.get("ok"):
        row.update(verdict="translated", detail="the earlier kernel has not measured it")
        return row
    verdict, difference = compared(earlier, translated["measure"])
    row.update(verdict="ok" if verdict == "same" else "differs", difference=difference)
    refuted = disproved().get((name, file))
    if verdict == "differs" and refuted is not None:
        solids, sheets = translated["measure"]["solids"], translated["measure"]["sheets"]
        kind = "volume" if "volume" in refuted else "area"
        here = solids["volume"] if kind == "volume" else sheets["area"]
        tolerance = VOLUME_TOLERANCE if kind == "volume" else SHEET_AREA_TOLERANCE
        apart = relative(refuted[kind], here or 0.0)
        if apart <= tolerance:
            row.update(verdict="disproved", difference=apart,
                       detail=f"the earlier kernel errs at {refuted['feature']}: an independent measurement measures"
                              f" {kind} {refuted[kind]}, here {here}; {refuted['evidence']}")
            return row
    if verdict == "differs":
        solids, sheets = translated["measure"]["solids"], translated["measure"]["sheets"]
        if earlier.get("volume") or solids["volume"]:
            row["detail"] = f"volume {earlier.get('volume')} there, {solids['volume']} here"
        else:
            old_area = _sheet_area(earlier)
            row["detail"] = (f"sheet area {old_area} there ({len(earlier.get('sheets', []))} sheets),"
                             f" {sheets['area']} here ({sheets['count']} sheets)")
    return row


def run_earlier(file):
    """What the earlier kernel measures of `file`: its line of JSON, or its failure as `ok` false and the reason."""
    command = ["node", EARLIER, MODULE, "measure", file]
    done = subprocess.run(limited(MEMORY_LIMIT, EARLIER_TIMEOUT, command), capture_output=True, text=True)
    try:
        return json.loads(done.stdout.strip().splitlines()[-1])
    except (IndexError, json.JSONDecodeError):
        reason = "timeout" if done.returncode == TIMED_OUT else (done.stderr or done.stdout).strip()[:300]
        return {"ok": False, "error": reason}


def diverge(cache, name, file, binary, every):
    """The prefixes of one part file built by both kernels, up to the first on which they part, or with `every` up to
    the first this kernel does not build (see the module): per prefix the number of features built, the last of them,
    the measure of each kernel and the verdict."""
    document = json.loads(cache.located(name, file).read_text())
    if document.get("kind", "part") != "part":
        raise SystemExit(f"{name}/{file} is an assembly; --diverge compares parts")
    features = document["features"]
    end = document.get("rollback")
    end = len(features) if end is None else min(int(end), len(features))
    rows = []
    with tempfile.TemporaryDirectory() as folder:
        for built in range(1, end + 1):
            last = features[built - 1]
            if last.get("type") == "sketch":
                continue
            prefix = Path(folder) / f"{built}.fwpart"
            prefix.write_text(json.dumps(dict(document, rollback=built)))
            kept = cache.earlier_prefix(name, file, built)
            if not kept.exists():
                kept.parent.mkdir(parents=True, exist_ok=True)
                kept.write_text(json.dumps(run_earlier(prefix)) + "\n")
            earlier = json.loads(kept.read_text())
            translated = translate(binary, prefix)
            # A part has one translation. It also visits the features behind the rollback, while the
            # measurement is of the part at the rollback. Stop positions and prefix lengths are one-based.
            stops = translated["stops"]
            reached = translated["outcome"] == "complete" or (
                translated["outcome"] == "stops" and stops[0]["position"] > built
            )
            row = {"built": built, "id": last.get("id"), "type": last.get("type"), "earlier": earlier,
                   "here": translated["measure"] if reached else None}
            if not earlier.get("ok") or earlier.get("errors"):
                row["verdict"] = "the earlier kernel fails: " + " ".join(earlier.get("errors") or [earlier.get("error")])
            elif not reached:
                row["verdict"] = "stops: " + (stops[0]["cause"] if stops else " | ".join(translated["notes"]))[:200]
            elif translated["measure"] is None:
                row["verdict"] = "not measurable here"
            else:
                verdict, difference = compared(earlier, translated["measure"])
                row["verdict"] = f"{verdict} {difference:.2%}"
            rows.append(row)
            if not row["verdict"].startswith("same") and not (every and row["verdict"].startswith("differs")):
                break
    return rows


def _prefix_measures(row):
    """Solid volume and sheet area in both kernels, from an empty part at the start of the tree.

    A prefix without a measurement has no changes to compare with the next prefix.
    """
    if row is None:
        return (0.0, 0.0), (0.0, 0.0)
    earlier, here = row["earlier"], row["here"]
    if here is None or not earlier.get("ok") or earlier.get("errors"):
        return None
    return ((earlier.get("volume") or 0.0, here["solids"]["volume"] or 0.0),
            (_sheet_area(earlier), here["sheets"]["area"]))


def described_prefix(row, before):
    """One line of the rollback comparison, with the change in each quantity from the preceding prefix.

    A failed feature has no share. Either kernel can gain or lose its last solid or sheet at a feature.
    """
    def measure(m, earlier):
        if m is None:
            return "-"
        if earlier:
            return f"volume {m.get('volume')} sheets {_sheet_area(m):.6g}"
        return f"volume {m['solids']['volume']} sheets {m['sheets']['area']:.6g}"
    line = (f"  {row['built']:3} {row['id']} {row['type']}: {row['verdict']}; there {measure(row['earlier'], True)};"
            f" here {measure(row['here'], False)}")
    previous, current = _prefix_measures(before), _prefix_measures(row)
    if previous is not None and current is not None:
        for unit, (old, new), (was_old, was_new) in zip(("mm³", "mm²"), current, previous):
            there, here = old - was_old, new - was_new
            if there or here:
                apart = f" ({(here - there) / abs(there):+.2%})" if there else ""
                line += f"; share ({unit}) there {there:.6g} here {here:.6g}{apart}"
    return line


def provenance(binary, cache):
    """What a run measured with: the commit of this checkout and whether its tree had changes, the translator and
    the hash of its file, and the module of the earlier kernel whose cache was read."""
    def git(*arguments):
        done = subprocess.run(["git", "-C", str(ROOT), *arguments], capture_output=True, text=True)
        return done.stdout.strip()
    digest = hashlib.sha256()
    with open(binary, "rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            digest.update(block)
    return {"commit": git("rev-parse", "HEAD"), "changed": bool(git("status", "--porcelain", "--untracked-files=no")),
            "binary": str(Path(binary).resolve()), "binary_sha256": digest.hexdigest(),
            "earlier_module": cache.of_module.name}


def rows_of(document):
    """The verdicts of a file written by `--json`: a list of rows, or an object with them under `rows`."""
    return document if isinstance(document, list) else document["rows"]


def ending(row):
    """How a file that is not `ok` ends, for telling whether it ends otherwise than before: its verdict, and for a
    stop the feature it stops at and its cause without what differs from run to run (`cause_group`)."""
    if row["verdict"] != "stops" or "stop" not in row:
        return row["verdict"], None, None
    return row["verdict"], row["stop"]["id"], cause_group(row["detail"])


def against(baseline, rows):
    """The files of `rows` the baseline holds, split into those gained, those lost and those that end otherwise,
    each a list of (baseline row, row)."""
    before = {(r["set"], r["file"]): r for r in baseline}
    gained, lost, moved = [], [], []
    for row in rows:
        old = before.get((row["set"], row["file"]))
        if old is None or not (old["counts"] or row["counts"]):
            continue
        was, now = old["verdict"] in MET, row["verdict"] in MET
        if now and not was:
            gained.append((old, row))
        elif was and not now:
            lost.append((old, row))
        elif not was and ending(old) != ending(row):
            moved.append((old, row))
    return gained, lost, moved


def described(row):
    """One line on how a file ends."""
    where = f" at {row['stop']['position']}/{row['stop']['total']} ({row['stop']['id']})" if "stop" in row else ""
    difference = f" {row['difference']:.2%}" if row["difference"] is not None else ""
    return f"{row['verdict']}{where}{difference} {row['detail'][:160]}"


def summary(rows):
    """The lines of the summary of the verdicts of one set."""
    counting = [r for r in rows if r["counts"]]
    failing = [r for r in rows if r["counts"] is False]
    unknown = [r for r in rows if r["counts"] is None]
    lines = [f"{len(rows)} files: the earlier kernel builds {len(counting)}, fails a feature in {len(failing)},"
             f" has not measured {len(unknown)}"]
    for title, group in (("the earlier kernel builds", counting), ("the earlier kernel fails a feature", failing),
                         ("not measured by the earlier kernel", unknown)):
        if not group:
            continue
        lines.append(f"  {title}:")
        for verdict, count in Counter(r["verdict"] for r in group).most_common():
            extra = ""
            if verdict == "ok":
                exact = sum(1 for r in group if r["verdict"] == "ok" and r["difference"] <= EXACT)
                extra = f" ({exact} to {EXACT:g})"
            if verdict == "stops":
                classes = Counter(cause_class(r["detail"]) for r in group if r["verdict"] == "stops")
                extra = " (" + ", ".join(f"{k}: {v}" for k, v in classes.most_common()) + ")"
            lines.append(f"    {count:5} {verdict}{extra}")
    return lines


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--cache", default=str(DEFAULT_CACHE), help="where located files and measures are kept")
    parser.add_argument("--corpus", help="a git checkout whose tracked part files are the set `corpus`")
    parser.add_argument("--folder", action="append", default=[], metavar="NAME=DIR", help="a folder as the set NAME")
    parser.add_argument("--set", action="append", default=[], dest="sets", help="only this set (repeatable)")
    parser.add_argument("--only", action="append", default=[], help="only files whose path contains this text")
    parser.add_argument("--type", action="append", default=[], dest="types", help="only files with this old feature")
    parser.add_argument("--earlier", action="store_true", help="let the earlier kernel locate and measure what is new")
    parser.add_argument("--build", action="store_true", help="build the translator of this checkout first")
    parser.add_argument("--binary", default=str(DEFAULT_BINARY), help="the translator, `pm-testing`")
    parser.add_argument("--jobs", type=int, default=3, help="files at a time")
    parser.add_argument("--list", action="store_true", help="list the files that count and are not ok")
    parser.add_argument("--all", action="store_true", help="with --list: also the files that do not count")
    parser.add_argument("--causes", action="store_true", help="rank what ends the translations of files that count")
    parser.add_argument("--json", help="write every verdict to this file, with what it was measured with")
    parser.add_argument("--baseline", help="compare file by file with the verdicts of this file of `--json`")
    parser.add_argument("--diverge", action="store_true", help="the earliest feature at which one file parts")
    parser.add_argument("--every", action="store_true", help="with --diverge: every prefix, past those that differ")
    args = parser.parse_args()

    cache = Cache(args.cache)
    sets = cache.sets()
    if args.corpus:
        sets["corpus"] = {"kind": "tracked", "root": str(Path(args.corpus).expanduser().resolve())}
    for folder in args.folder:
        name, _, directory = folder.partition("=")
        sets[name] = {"kind": "folder", "root": str(Path(directory).expanduser().resolve())}
    if args.corpus or args.folder:
        cache.remember(sets)
    if not sets:
        parser.error("no set is known yet: name one with --corpus or --folder")
    chosen = {name: s for name, s in sets.items() if not args.sets or name in args.sets}

    if args.build:
        build = ["cargo", "build", "-p", "pm-testing"]
        subprocess.run(limited(BUILD_MEMORY_LIMIT, EARLIER_TIMEOUT, build), cwd=ROOT / "kernel", check=True)
    if not Path(args.binary).exists():
        parser.error(f"{args.binary} is not built: pass --build or --binary")

    work = [(name, s["root"], file) for name, s in chosen.items() for file in files_of(s["kind"], s["root"])
            if all(text in file for text in args.only)]
    if args.diverge:
        if len(work) != 1:
            parser.error(f"--diverge compares one file; --set and --only leave {len(work)}")
        name, _, file = work[0]
        rows = diverge(cache, name, file, args.binary, args.every)
        print(f"{name}/{file}:")
        for before, row in zip([None, *rows], rows):
            print(described_prefix(row, before))
        parting = [row for row in rows if not row["verdict"].startswith("same")]
        parted = bool(parting)
        print(f"earliest divergence: {parting[0]['built']} ({parting[0]['id']} {parting[0]['type']})" if parted
              else "no divergence: every prefix is the same part")
        sys.exit(1 if parted else 0)
    with concurrent.futures.ThreadPoolExecutor(args.jobs) as pool:
        if args.earlier:
            list(pool.map(lambda w: locate(cache, *w), work))
            list(pool.map(lambda w: measure_earlier(cache, *w), work))
        rows = list(pool.map(lambda w: judge(cache, w[0], w[2], args.binary), work))
    if args.types:
        rows = [r for r in rows if any(t in r.get("types", []) for t in args.types)]

    for name in chosen:
        of_set = [r for r in rows if r["set"] == name]
        print(f"{name}: " + "\n".join(summary(of_set)))
    counting = [r for r in rows if r["counts"]]
    met = [r for r in counting if r["verdict"] == "ok"]
    refuted = [r for r in counting if r["verdict"] == "disproved"]
    undecided = [r for r in rows if r["counts"] is None]
    print(f"goal: {len(met)} of {len(counting)} files the earlier kernel builds are ok"
          + (f", {len(refuted)} more agree with an independent measurement that disproves the earlier one" if refuted
             else "")
          + (f"; {len(undecided)} files are not measured by the earlier kernel yet" if undecided else ""))

    if args.causes:
        groups = Counter(cause_group(r["detail"]) for r in counting if r["verdict"] == "stops")
        print("what ends the translations of the files that count:")
        for cause, count in groups.most_common():
            print(f"  {count:4} {cause}")
    if args.list:
        for r in rows:
            if r["verdict"] == "ok" or not (r["counts"] or args.all):
                continue
            print(f"  {r['set']}/{r['file']}: {described(r)}")
    if args.json:
        document = dict(provenance(args.binary, cache), rows=rows)
        Path(args.json).write_text(json.dumps(document, indent=1) + "\n")
    if args.baseline:
        baseline = json.loads(Path(args.baseline).read_text())
        gained, lost, moved = against(rows_of(baseline), rows)
        since = baseline.get("commit", "?")[:9] if isinstance(baseline, dict) else "?"
        print(f"against the baseline of {since}: {len(gained)} gained, {len(lost)} lost,"
              f" {len(moved)} end otherwise")
        for title, pairs in (("lost", lost), ("gained", gained), ("ends otherwise", moved)):
            for old, row in pairs:
                print(f"  {title}: {row['set']}/{row['file']}: {described(old)}  ->  {described(row)}")
        sys.exit(1 if lost else 0)
    sys.exit(0 if counting and len(met) + len(refuted) == len(counting) and not undecided else 1)


if __name__ == "__main__":
    main()
