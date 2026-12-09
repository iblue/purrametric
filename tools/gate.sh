#!/usr/bin/env bash
# The slow steps of the gate side by side: the kernel's tests and the examples of its doc comments
# (`tools/kernel_tests.sh`), the kernel's own lints over the WebAssembly target
# (`cargo dylint --all -- -p pm-wasm --target wasm32-unknown-unknown`) and the end-to-end tests of the app
# (`npm run e2e`).
#
# A build holds cargo's lock of the kernel's build directory, so the builds run first, one after the other: the tests
# and the libraries of the kernel in the profile of the tests (`cargo nextest run --workspace --no-run`, the build of
# `tools/kernel_tests.sh`), then the debug server the end-to-end tests talk to (`cargo build -p pm-server`, the build of
# their servers). The two are two calls of cargo, as they build in two profiles (the tests in `test`, the server in
# `dev`), which share no artifacts. The lints build with a toolchain of their own into a build directory of their own,
# so they start at once, beside the builds. Then the tests, the doc tests and the end-to-end tests run side by side and
# build nothing: each step finds its build done.
#
# Every step runs under a memory limit of its own (`systemd-run --user --scope -p MemoryMax=6G`, `MEMORY_LIMIT`) and
# writes into a log of its own. The builds show their output as they run; then a line tells when each step ended, with
# its status and its wall time. At the end the log of every step that failed follows in full, and of every step that
# passed the lines in which it sums up what it ran (nextest's summary and one line per crate of the doc tests,
# Playwright's counts, the end of the lints' check and their warnings). Exits with a status other than 0 if a build or a
# step failed, after every step that started has ended.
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

# The memory each step and each build may take: what every process of the repository is started with, so that a step
# that runs away ends alone instead of taking the machine with it.
MEMORY_LIMIT=6G

# Runs a command under `MEMORY_LIMIT`, in a scope of its own.
limited() {
  systemd-run --user --scope --quiet -p MemoryMax="$MEMORY_LIMIT" "$@"
}

declare -A step_of started summary
failed=()
passed=()

# Starts a step in the background: its name, the directory it runs in, the extended regular expression of the lines of
# its log that sum it up, and its command, whose output goes to its log.
start() {
  local name=$1 dir=$2
  summary[$name]=$3
  shift 3
  (cd "$dir" && limited "$@") >"$logs/$name.log" 2>&1 &
  step_of[$!]=$name
  started[$name]=$SECONDS
  echo "gate: $name started"
}

# Waits for the next step to end and records how it ended.
await_one() {
  local pid status=0
  wait -n -p pid || status=$?
  local name=${step_of[$pid]}
  unset "step_of[$pid]"
  local took=$((SECONDS - started[$name]))
  if ((status == 0)); then
    passed+=("$name")
    echo "gate: $name passed after $took s"
  else
    failed+=("$name")
    echo "gate: $name failed (status $status) after $took s"
  fi
}

begin=$SECONDS
start dylint-wasm "$kernel" '^(warning|error)|Finished' cargo dylint --all -- -p pm-wasm --target wasm32-unknown-unknown

echo "gate: building the kernel's tests and the debug server"
built=0
(cd "$kernel" && limited cargo nextest run --workspace --no-run && limited cargo build -p pm-server) || built=$?
if ((built == 0)); then
  echo "gate: built after $((SECONDS - begin)) s"
  start kernel-tests "$root" '^ +Summary |^test result:' tools/kernel_tests.sh
  start e2e "$app" '^ +[0-9]+ (passed|failed|flaky|skipped|did not run)' npm run e2e
else
  failed+=(build)
  echo "gate: the build failed"
fi

while ((${#step_of[@]} > 0)); do
  await_one
done

for name in "${passed[@]}"; do
  echo
  echo "gate: $name in short:"
  grep -E "${summary[$name]}" "$logs/$name.log"
done
for name in "${failed[@]}"; do
  if [[ -f $logs/$name.log ]]; then
    echo
    echo "gate: the log of $name:"
    cat "$logs/$name.log"
  fi
done

echo
echo "gate: $((SECONDS - begin)) s; passed: ${passed[*]:-none}; failed: ${failed[*]:-none}"
((${#failed[@]} == 0))
