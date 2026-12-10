#!/usr/bin/env bash
# The slow steps of the gate side by side: the kernel's tests and the examples of its doc comments
# (`tools/kernel_tests.sh`), the kernel's own lints over the WebAssembly target
# (`cargo dylint --all -- -p pm-wasm --target wasm32-unknown-unknown`) and the end-to-end tests of the app
# (`npm run e2e`).
#
# A build holds cargo's lock of the kernel's build directory, so the builds run first, one after the other, as the step
# `build`: the tests and the libraries of the kernel in the profile of the tests
# (`cargo nextest run --workspace --no-run`, the build of `tools/kernel_tests.sh`), then the debug server the
# end-to-end tests talk to (`cargo build -p pm-server`, the build of their servers). The two are two calls of cargo,
# as they build in two profiles (the tests in `test`, the server in `dev`), which share no artifacts. The lints build
# with a toolchain of their own into a build directory of their own, so they start at once, beside the builds. Then
# the tests, the doc tests and the end-to-end tests run side by side and build nothing: each step finds its build done.
#
# The end-to-end tests take the processors first and the kernel's tests fill what they leave (`FILLER_NICENESS`): the
# end-to-end tests are the longer chain (pages that each wait for their own rendering and kernel), the kernel's tests
# the larger amount of work in shorter pieces, so that both end together instead of the end-to-end tests running on
# after the kernel's tests are done.
#
# Every step runs under a memory limit of its own (`systemd-run --user --scope -p MemoryMax=…`: `BUILD_MEMORY_LIMIT` for
# a step that compiles, `MEMORY_LIMIT` for a step that runs what was built) and writes into a log of its own. A line
# tells when each step started and when it ended, with its status and its wall time. At the end the log of every step
# that failed follows in full, and of every step that passed the lines in which it sums up what it ran (nextest's
# summary and one line per crate of the doc tests, Playwright's counts, the ends of the builds and of the lints' check,
# and the lints' warnings). Exits with a status other than 0 if a build or a step failed, after every step that started
# has ended.
#
#     tools/gate.sh       # from anywhere in the repository
#
# Takes no arguments: it checks everything. The fast checks (`cargo fmt`, `cargo clippy`, the native lints,
# `npm run check`) run on their own.

set -uo pipefail

if (($# > 0)); then
  echo "usage: tools/gate.sh (no arguments)" >&2
  exit 2
fi

root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
kernel=$root/kernel
app=$root/app

logs=$(mktemp -d)
# The steps still running when the script ends early are ended with it.
trap 'jobs -pr | xargs -r kill 2>/dev/null; rm -rf "$logs"' EXIT

# The memory a step that runs what was built may take: what every process of the repository is started with, so that a
# step that runs away ends alone instead of taking the machine with it.
MEMORY_LIMIT=6G

# The memory a step that compiles may take: what every compilation of the repository is started with. Above
# `MEMORY_LIMIT`, because a compiler holds a whole crate, and a link of the release profile the whole kernel, at once.
BUILD_MEMORY_LIMIT=8G

# Runs a command under a memory limit (the first argument), in a scope of its own.
limited() {
  local limit=$1
  shift
  systemd-run --user --scope --quiet -p MemoryMax="$limit" "$@"
}

# The niceness of the step that fills the processors the others leave: 10, under which the scheduler gives a process
# about a tenth of the share of one at the default niceness of 0, so that the steps at 0 take what they ask for and the
# filler still never stalls.
FILLER_NICENESS=10

declare -A step_of started summary
failed=()
passed=()

# Starts a step in the background: its name, the directory it runs in, the extended regular expression of the lines of
# its log that sum it up, its memory limit, and its command, whose output goes to its log.
start() {
  local name=$1 dir=$2 limit=$4
  summary[$name]=$3
  shift 4
  (cd "$dir" && limited "$limit" "$@") >"$logs/$name.log" 2>&1 &
  step_of[$!]=$name
  started[$name]=$SECONDS
  echo "gate: $name started"
}

# Waits for the next step to end and records how it ended; `ended` names it, `ended_status` is its exit status.
ended=
ended_status=0
await_one() {
  local pid
  ended_status=0
  wait -n -p pid || ended_status=$?
  ended=${step_of[$pid]}
  unset "step_of[$pid]"
  local took=$((SECONDS - started[$ended]))
  if ((ended_status == 0)); then
    passed+=("$ended")
    echo "gate: $ended passed after $took s"
  else
    failed+=("$ended")
    echo "gate: $ended failed (status $ended_status) after $took s"
  fi
}

begin=$SECONDS
start dylint-wasm "$kernel" '^(warning|error)|Finished' "$BUILD_MEMORY_LIMIT" \
  cargo dylint --all -- -p pm-wasm --target wasm32-unknown-unknown
start build "$kernel" 'Finished' "$BUILD_MEMORY_LIMIT" \
  sh -c 'cargo nextest run --workspace --no-run && cargo build -p pm-server'

while ((${#step_of[@]} > 0)); do
  await_one
  # The tests and the end-to-end tests run once their builds are done, and not after a failed build.
  if [[ $ended == build ]] && ((ended_status == 0)); then
    start kernel-tests "$root" '^ +Summary |^test result:' "$MEMORY_LIMIT" \
      nice -n "$FILLER_NICENESS" tools/kernel_tests.sh
    start e2e "$app" '^ +[0-9]+ (passed|failed|flaky|skipped|did not run)' "$MEMORY_LIMIT" npm run e2e
  fi
done

for name in "${passed[@]}"; do
  echo
  echo "gate: $name in short:"
  grep -E "${summary[$name]}" "$logs/$name.log"
done
for name in "${failed[@]}"; do
  echo
  echo "gate: the log of $name:"
  cat "$logs/$name.log"
done

echo
echo "gate: $((SECONDS - begin)) s; passed: ${passed[*]:-none}; failed: ${failed[*]:-none}"
((${#failed[@]} == 0))
