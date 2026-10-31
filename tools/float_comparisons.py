#!/usr/bin/env python3
"""Counts the reports of the lint `float_comparison` per crate of the kernel.

Runs `cargo dylint --all -- --all-targets` in `kernel/` with messages as JSON, counts each place the lint reports once per crate (a
crate built for several targets reports a place more than once), and prints the crates in the order of the layers,
top to bottom, with the total at the end. The packages that migrate the comparisons of a crate measure their progress
by it; a crate at zero can deny the lint.

    python3 tools/float_comparisons.py          # all crates
    python3 tools/float_comparisons.py --places # and every place, by crate

Exits with 1 if `cargo dylint` fails.
"""

import argparse
import json
import subprocess
import sys
import tomllib
from collections import defaultdict
from pathlib import Path

KERNEL = Path(__file__).resolve().parent.parent / "kernel"
LINT = "float_comparison"
PREFIX = "pm-"


def layer_order():
    """The crates of the kernel top to bottom, as `kernel/layers.toml` lists them."""
    with open(KERNEL / "layers.toml", "rb") as f:
        return list(tomllib.load(f)["crates"])


def reports():
    """The places the lint reports, as a map crate → set of (file, line, column, message)."""
    command = ["cargo", "dylint", "--all", "--", "--all-targets", "--message-format=json"]
    result = subprocess.run(command, cwd=KERNEL, stdout=subprocess.PIPE, text=True)
    if result.returncode != 0:
        sys.exit(f"`{' '.join(command)}` failed with exit code {result.returncode}")
    places = defaultdict(set)
    for line in result.stdout.splitlines():
        if not line.startswith("{"):
            continue
        record = json.loads(line)
        message = record.get("message")
        if record.get("reason") != "compiler-message" or not message:
            continue
        if (message.get("code") or {}).get("code") != LINT:
            continue
        span = next(s for s in message["spans"] if s["is_primary"])
        # The id of a package of the workspace ends in `#<name>@<version>`.
        crate = record["package_id"].rsplit("#", 1)[-1].split("@")[0].removeprefix(PREFIX)
        places[crate].add((span["file_name"], span["line_start"], span["column_start"], message["message"]))
    return places


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--places", action="store_true", help="list every place, by crate")
    args = parser.parse_args()

    places = reports()
    order = layer_order()
    crates = order + sorted(c for c in places if c not in order)
    width = max(len(PREFIX + c) for c in crates)
    for crate in crates:
        print(f"{PREFIX + crate:<{width}}  {len(places.get(crate, ())):>5}")
    print(f"{'total':<{width}}  {sum(len(p) for p in places.values()):>5}")
    if args.places:
        for crate in crates:
            for file, line, column, message in sorted(places.get(crate, ())):
                print(f"{PREFIX + crate}: {file}:{line}:{column}: {message}")


if __name__ == "__main__":
    main()
