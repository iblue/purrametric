#!/usr/bin/env bash
# The gate: every check a change passes before it goes to main.
#
#     tools/gate.sh       # from anywhere in the repository
#
# First the steps that compile the kernel, one after the other, so that one build at a time holds memory: the formatting
# (`fmt`), clippy (`clippy`), the kernel's own lints over the native and over the WebAssembly target (`dylint`,
# `dylint-wasm`), and the tests with the libraries in the profile of the tests (`build`, `tools/build_kernel_tests.sh`),
# the build of `tools/kernel_tests.sh`. It also makes the debug server the end-to-end tests talk to, since that crate
# has an integration test: they run this one (`PM_SERVER_PROGRAM`), so the kernel is not built again in another profile.
# Beside these steps run the checks of the app (`app-check`: types, lint, formatting and unit tests).
#
# Then, unless the build failed, the kernel's tests with the examples of its doc comments (`kernel-tests`) and the
# end-to-end tests of the app (`e2e`) side by side. Both find their build done.
#
# The end-to-end tests take the processors first and the kernel's tests fill what they leave (`FILLER_NICENESS`): the
# end-to-end tests are the longer chain (pages that each wait for their own rendering and kernel), the kernel's tests
# the larger amount of work in shorter pieces, so that both end together instead of the end-to-end tests running on
# after the kernel's tests are done.
#
# What depends on the kernel alone is not checked twice: if a gate on this machine, in whatever worktree, has passed
# every check of the kernel in the state it has now (`tools/kernel_state.sh`), only `build` runs of them, which then has
# little or nothing to do and gives the end-to-end tests their server. The states that passed stand in `PASSED_STATES`;
# without that file everything runs.
#
# The gate is a heavy job that runs alone (`tools/heavy.sh --alone`), also on a machine that allows several: it waits
# until no other one runs. Every step runs under a memory limit of its own (`systemd-run --user --scope -p MemoryMax=…`:
# `BUILD_MEMORY_LIMIT_GB` for a step that compiles, `TESTS_MEMORY_LIMIT` for the kernel's tests, `MEMORY_LIMIT` for any
# other) and writes into a log of its own. A line tells when each step started and when it ended, with its status and
# its wall time. At the end the log of every step that failed follows in full, and of every step that passed the lines
# in which it sums up what it ran. Exits with a status other than 0 if a step failed, after every step that started has
# ended.
#
# Takes no arguments: it checks everything that has not passed.

set -uo pipefail

if (($# > 0)); then
  echo "usage: tools/gate.sh (no arguments)" >&2
  exit 2
fi

root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
kernel=$root/kernel
app=$root/app

# The memory a step that compiles may take, in GiB. Above `MEMORY_LIMIT`, because every compiler beside the others holds
# a whole crate at once, and twice what any other build of the repository may take, because the gate runs alone.
BUILD_MEMORY_LIMIT_GB=16

# The compilers of such a step side by side. They hold up to 13.1 GiB together while the tests are built (measured),
# 1.3 GiB each, so the limit has no room for an eleventh and twelfth besides the page cache.
BUILD_COMPILERS=10

if [[ -z ${PURRAMETRIC_HEAVY_JOB:-} ]]; then
  exec "$root/tools/heavy.sh" --alone --own-limits --memory "$BUILD_MEMORY_LIMIT_GB" "$root/tools/gate.sh"
fi

logs=$(mktemp -d)
# The steps still running when the script ends early are ended with it.
trap 'jobs -pr | xargs -r kill 2>/dev/null; rm -rf "$logs"' EXIT

# The memory a step that runs what was built may take: what every process of the repository is started with, so that a
# step that runs away ends alone instead of taking the machine with it.
MEMORY_LIMIT=6G

# The memory the kernel's tests may take. The largest of them runs every part test on all threads and holds about 5 GB on
# 32 threads (measured), the short tests and the compilation of the doc examples run beside it.
TESTS_MEMORY_LIMIT=8G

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

# The states of the kernel that passed, a key per line, for all worktrees of the repository.
PASSED_STATES=$(git -C "$root" rev-parse --path-format=absolute --git-common-dir)/kernel-states-passed

declare -A step_of started summary
failed=()
passed=()
skipped=()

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

# The steps that compile the kernel, in the order they run: the quick ones first, and the build of the tests last, which
# the tests follow.
compile_steps=(fmt clippy dylint dylint-wasm build)

# The checks of the kernel: the steps whose result depends on its state alone.
kernel_checks=("${compile_steps[@]}" kernel-tests)

# The state of the kernel that is checked; empty if it cannot be told, which then counts as one that never passed.
kernel_state=$("$root/tools/kernel_state.sh") || kernel_state=
if [[ -n $kernel_state && -e $PASSED_STATES ]] && grep -qxF "$kernel_state" "$PASSED_STATES"; then
  compile_steps=(build)
  skipped=(fmt clippy dylint dylint-wasm kernel-tests)
  echo "gate: the kernel is in a state that passed; skipped: ${skipped[*]}"
fi

# Whether every check of the kernel ran and passed.
kernel_passed() {
  local check
  for check in "${kernel_checks[@]}"; do
    [[ " ${passed[*]} " == *" $check "* ]] || return 1
  done
}

# Starts the next of the steps that compile, if one is left.
start_next_compile() {
  ((${#compile_steps[@]} > 0)) || return 0
  local name=${compile_steps[0]}
  compile_steps=("${compile_steps[@]:1}")
  local compile=(start "$name" "$kernel" '^(warning|error)|Finished' "${BUILD_MEMORY_LIMIT_GB}G"
    env CARGO_BUILD_JOBS="$BUILD_COMPILERS")
  case $name in
    fmt) "${compile[@]}" cargo fmt --all -- --check ;;
    clippy) "${compile[@]}" cargo clippy --workspace --all-targets -- -D warnings ;;
    dylint) "${compile[@]}" cargo dylint --all -- --all-targets ;;
    dylint-wasm) "${compile[@]}" cargo dylint --all -- -p pm-wasm --target wasm32-unknown-unknown ;;
    build) "${compile[@]}" "$root/tools/build_kernel_tests.sh" ;;
  esac
}

begin=$SECONDS
start app-check "$app" '^ +(Test Files|Tests) ' "$MEMORY_LIMIT" npm run check
start_next_compile

while ((${#step_of[@]} > 0)); do
  await_one
  case $ended in
    fmt | clippy | dylint | dylint-wasm) start_next_compile ;;
    build)
      # Not after a failed build: the tests would run what an earlier one left.
      if ((ended_status == 0)); then
        if ((${#skipped[@]} == 0)); then
          start kernel-tests "$root" '^ +Summary |^test result:' "$TESTS_MEMORY_LIMIT" \
            nice -n "$FILLER_NICENESS" tools/kernel_tests.sh
        fi
        start e2e "$app" '^ +[0-9]+ (passed|failed|flaky|skipped|did not run)' "$MEMORY_LIMIT" \
          env PM_SERVER_PROGRAM="$kernel/target/debug/pm-server" npm run e2e
      fi
      ;;
  esac
done

# Not if a file changed while the steps ran: they may have checked some of it before and some after.
if [[ -n $kernel_state ]] && kernel_passed && [[ $("$root/tools/kernel_state.sh") == "$kernel_state" ]]; then
  echo "$kernel_state" >>"$PASSED_STATES"
fi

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
echo "gate: $((SECONDS - begin)) s; passed: ${passed[*]:-none}; skipped: ${skipped[*]:-none}; failed: ${failed[*]:-none}"
((${#failed[@]} == 0))
