#!/usr/bin/env bash
# Names the state of everything the gate's checks of the kernel depend on: prints a key that is the same for two states
# of a worktree exactly if those checks have the same to check.
#
#     tools/kernel_state.sh       # from anywhere in the repository
#
# The key covers the files of the worktree as they are, committed or not, except those that git ignores and those in
# `NOT_READ`, and the versions of the tools the checks run. A file nobody thought of is covered: only what is known not
# to be read is left out. Reads the worktree and leaves its index as it is.
#
# Ends with a status other than 0 and prints no key if git or one of the tools fails. Takes no arguments.

set -euo pipefail

# What neither the build of the kernel nor its lints and tests read, as pathspecs of git: the app, the desktop app (a
# workspace of its own), the documentation, also that beside these folders, and the settings of the repository's host.
readonly NOT_READ=(':!app' ':!desktop' ':!doc' ':!.github' ':(exclude,glob)*.md')

# What they do read of the app: the types of the protocol, which the tests of `pm-protocol` write.
readonly READ_IN_APP=app/packages/protocol/src/generated

if (($# > 0)); then
  echo "usage: tools/kernel_state.sh (no arguments)" >&2
  exit 2
fi

cd "$(dirname "${BASH_SOURCE[0]}")/.."

# An index of its own, which takes up the files as they are; a copy of the worktree's, so that git reads again only
# what has changed.
scratch=$(mktemp -d)
trap 'rm -rf "$scratch"' EXIT
cp "$(git rev-parse --git-path index)" "$scratch/index"
export GIT_INDEX_FILE=$scratch/index
git add --all

{
  git ls-files --stage -- . "${NOT_READ[@]}"
  git ls-files --stage -- "$READ_IN_APP"
  rustc -vV
  cargo nextest --version
  cargo dylint --version
  # The tests of the pretty printers run it.
  gdb --version
} >"$scratch/state"
sha256sum <"$scratch/state" | cut -d ' ' -f 1
