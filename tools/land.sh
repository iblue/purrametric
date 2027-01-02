#!/usr/bin/env bash
# Lands the commits of this worktree on main: merges them with those of every other worktree that waits to land, runs
# the gate once for all of them, and pushes.
#
#     tools/land.sh       # from anywhere in the worktree, with everything committed
#
# The call marks its commits as ready and waits for its turn, one landing at a time. The landing whose turn it is takes
# everything that is ready by then, so of several that wait the first lands them all and the others find that nothing is
# left to do: however many wait, their commits pass the gate once, not once each.
#
# The gate runs on the merged state, in a worktree of its own beside the repository (`<repository>-land`), whose build
# directory stays warm from one landing to the next. This worktree is not touched. Commits that conflict with main or
# with those before them are left out and stay ready for the next landing; if they are the caller's own, the call fails.
#
# If the gate fails for several, the caller's commits run through it alone: they land if they pass, and the call fails
# if they do not. The others are no longer taken along by anyone, so each lands or fails on its own turn.
#
# If main has moved while the gate ran, it is merged in and pushed without a second gate.
#
# Commits that change documents only (`DOCUMENTS`) have nothing the gate checks: they are merged with main and pushed at
# once, without the gate and without waiting for the landing that runs.
#
# Ends with 0 when the commits of the caller are on main, with another status if not. Takes no arguments.

set -euo pipefail

if (($# > 0)); then
  echo "usage: tools/land.sh (no arguments)" >&2
  exit 2
fi

# Where the commits that are ready are marked, one ref per branch; the worktrees of a repository share its refs.
readonly READY=refs/ready

# The files no check of the gate reads, as pathspecs of git: the Markdown in the root and under `doc/`. Not that of the
# app, whose formatting is checked, and not that of the kernel, whose tests may read every file beside them.
readonly DOCUMENTS=(':(glob)*.md' ':(glob)doc/**/*.md')

# How often the push is tried again when main moved between the merge and the push.
readonly PUSH_ATTEMPTS=5

say() {
  echo "land: $*"
}
fail() {
  echo "land: $*" >&2
  exit 1
}

cd "$(git rev-parse --show-toplevel)"
common=$(git rev-parse --path-format=absolute --git-common-dir)
land=$(dirname "$common")-land

[[ $PWD != "$land" ]] || fail "this is the worktree of the landings; run it in the worktree of the change"
[[ -z $(git status --porcelain) ]] || fail "there are changes that are not committed"

name=$(git symbolic-ref --quiet --short HEAD || git rev-parse --short HEAD)
commit=$(git rev-parse HEAD)

# Whether the commit is on the main of the remote, as last fetched.
is_landed() {
  git merge-base --is-ancestor "$1" origin/main
}

git fetch --quiet origin main
if is_landed "$commit"; then
  say "$name is on main already"
  exit 0
fi

# Whether the commits that are not on main change documents and nothing else. A file that is renamed counts under both of
# its names.
changes_only_documents() {
  local changed documents
  changed=$(git diff --no-renames --name-only "origin/main...$commit") || return 1
  documents=$(git diff --no-renames --name-only "origin/main...$commit" -- "${DOCUMENTS[@]}") || return 1
  [[ -n $changed && $changed == "$documents" ]]
}

# Merges the commit with main and pushes it, in no worktree, so that a landing that runs is not disturbed: it takes up
# what came to main before it pushes.
land_documents() {
  local attempt tree landed
  for ((attempt = 1; attempt <= PUSH_ATTEMPTS; attempt++)); do
    git fetch --quiet origin main
    landed=$commit
    if ! git merge-base --is-ancestor origin/main "$commit"; then
      tree=$(git merge-tree --write-tree origin/main "$commit") ||
        fail "$name conflicts with main; merge main into it first"
      landed=$(git commit-tree "$tree" -p origin/main -p "$commit" -m "Merge $name")
    fi
    if git push --quiet origin "$landed:refs/heads/main"; then
      say "$name landed as $(git rev-parse --short "$landed") without the gate: it changes documents only"
      return 0
    fi
  done
  fail "main moved $PUSH_ATTEMPTS times between the merge and the push"
}

if changes_only_documents; then
  land_documents
  exit 0
fi

git update-ref "$READY/$name" "$commit"
# Only as long as it marks this commit: a later call may have marked a newer one.
trap 'git update-ref -d "$READY/$name" "$commit" 2>/dev/null || true' EXIT

exec {turn}>>"$common/landing.lock"
if ! flock --nonblock "$turn"; then
  say "$name is ready; waiting for the landing that runs"
  flock "$turn"
fi

git fetch --quiet origin main
if is_landed "$commit"; then
  say "$name was landed by another call"
  exit 0
fi

# Brings the worktree of the landings to main.
reset_to_main() {
  if [[ -d $land ]]; then
    git -C "$land" reset --quiet --hard
    git -C "$land" clean --quiet -d --force
    git -C "$land" checkout --quiet --detach origin/main
  else
    git worktree add --quiet --detach "$land" origin/main
  fi
}

# Merges a commit into the worktree of the landings; fails and leaves the worktree as it was if they conflict.
merge() {
  local what=$1 which=$2
  if ! git -C "$land" merge --quiet --no-edit -m "Merge $what" "$which" >/dev/null; then
    git -C "$land" merge --abort
    return 1
  fi
}

# Runs the gate over the worktree of the landings, with the packages of the app that its lock file names. The turn is
# not passed on: a process the gate leaves behind would keep it.
gate() {
  local app=$land/app
  if [[ ! $app/node_modules/.package-lock.json -nt $app/package-lock.json ]]; then
    (cd "$app" && npm ci --prefer-offline --no-audit --no-fund) || return 1
  fi
  "$land/tools/gate.sh"
} {turn}>&-

# Pushes the worktree of the landings to main, with what came to main meanwhile.
push() {
  local attempt
  for ((attempt = 1; attempt <= PUSH_ATTEMPTS; attempt++)); do
    git fetch --quiet origin main
    if ! git -C "$land" merge-base --is-ancestor origin/main HEAD; then
      merge "main" origin/main || fail "main moved and conflicts with what was checked; merge main into $name first"
    fi
    if git -C "$land" push --quiet origin HEAD:refs/heads/main; then
      return 0
    fi
  done
  fail "main moved $PUSH_ATTEMPTS times between the merge and the push"
}

reset_to_main
merge "$name" "$commit" || fail "$name conflicts with main; merge main into it first"

# The others that are ready, by name with their commits.
declare -A others=()
while read -r ref other; do
  other_name=${ref#"$READY/"}
  if [[ $other_name == "$name" ]]; then
    continue
  elif is_landed "$other"; then
    git update-ref -d "$ref" "$other"
  elif merge "$other_name" "$other"; then
    others[$other_name]=$other
  else
    say "$other_name conflicts with the others and waits for the next landing"
  fi
done < <(git for-each-ref --sort=committerdate --format='%(refname) %(objectname)' "$READY")

say "checking $name${others[*]:+ with ${!others[*]}}"
if ! gate; then
  ((${#others[@]} > 0)) || fail "$name does not pass the gate"
  say "the gate failed for $name with ${!others[*]}; checking $name alone"
  for other_name in "${!others[@]}"; do
    git update-ref -d "$READY/$other_name" "${others[$other_name]}" 2>/dev/null || true
  done
  others=()
  reset_to_main
  merge "$name" "$commit" || fail "$name conflicts with main; merge main into it first"
  gate || fail "$name does not pass the gate"
fi

push
for other_name in "${!others[@]}"; do
  git update-ref -d "$READY/$other_name" "${others[$other_name]}" 2>/dev/null || true
done
say "$name${others[*]:+ and ${!others[*]}} landed as $(git -C "$land" rev-parse --short HEAD)"
