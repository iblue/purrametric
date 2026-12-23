#!/usr/bin/env bash
# Runs a heavy job: a command that compiles more than a crate or two, or that runs all tests. One heavy job runs at a
# time on the machine, whatever worktree it belongs to; the next one waits for its turn.
#
#     tools/heavy.sh <command> [argument…]                 # e.g. tools/heavy.sh cargo nextest run -p pm-operations
#     tools/heavy.sh --own-limits <command> [argument…]    # a job that starts its own steps, each under a limit
#
# The job runs in a scope of its own that may take `MEMORY_LIMIT_GB`, so that one that runs away ends alone instead of
# taking the machine with it, and with `COMPILERS` compilers side by side. With `--own-limits` the job itself gets no
# limit: it gives one to each of its steps (`tools/gate.sh`).
#
# Called from within a heavy job it runs the command at once, as a part of that job. The lock is a file that
# `flock <file> <command>` takes as well, so a job started that way counts as one too.
#
# Ends with the status of the command. A signal that ends this script ends the command first.

set -euo pipefail

# The file whose lock is the turn. One for the machine, not one per worktree: they share the memory.
readonly LOCK=/tmp/purrametric-build.lock

# The memory of a job, in GiB: what every command of the repository may take.
readonly MEMORY_LIMIT_GB=8

# The memory that stays free for everything else on the machine when a job starts, in GiB: the editor, the browser and
# the commands that are not heavy jobs. A choice.
readonly RESERVE_GB=12

# How often the job looks whether that memory is free, in seconds.
readonly MEMORY_POLL=5

# The compilers side by side: the largest crates take 1 to 2.7 GiB each, and five of them stay within the memory of a
# job where eight do not.
readonly COMPILERS=5

own_limits=
if [[ ${1:-} == --own-limits ]]; then
  own_limits=1
  shift
fi
if (($# == 0)); then
  echo "usage: tools/heavy.sh [--own-limits] <command> [argument…]" >&2
  exit 2
fi

# Whether this process is part of a heavy job: this script says so to its command, and `flock` leaves its lock open.
within_heavy_job() {
  [[ -n ${PURRAMETRIC_HEAVY_JOB:-} ]] && return 0
  local open
  for open in /proc/"$$"/fd/*; do
    [[ $open -ef $LOCK ]] && return 0
  done
  return 1
}

# The memory that is free on the machine, in GiB, what the caches would give back included.
available_gb() {
  awk '/^MemAvailable:/ { print int($2 / 1024 / 1024) }' /proc/meminfo
}

run=("$@")
if within_heavy_job; then
  exec env PURRAMETRIC_HEAVY_JOB=1 "${run[@]}"
fi

exec {turn}>>"$LOCK"
if ! flock --nonblock "$turn"; then
  echo "heavy: waiting for another heavy job on this machine" >&2
  flock "$turn"
fi
if (($(available_gb) < MEMORY_LIMIT_GB + RESERVE_GB)); then
  echo "heavy: waiting for $((MEMORY_LIMIT_GB + RESERVE_GB)) GiB of free memory" >&2
  while (($(available_gb) < MEMORY_LIMIT_GB + RESERVE_GB)); do
    sleep "$MEMORY_POLL"
  done
fi

export PURRAMETRIC_HEAVY_JOB=1
export CARGO_BUILD_JOBS=${CARGO_BUILD_JOBS:-$COMPILERS}
if [[ -z $own_limits ]]; then
  run=(systemd-run --user --scope --quiet -p MemoryMax="${MEMORY_LIMIT_GB}G" "${run[@]}")
fi

# The lock is closed for the command: a process it leaves behind would keep the turn for good.
"${run[@]}" {turn}>&- <&0 &
job=$!
trap 'kill "$job" 2>/dev/null || true' INT TERM HUP
status=0
wait "$job" || status=$?
# A signal ends the wait before the command has ended: the turn ends with the command.
while kill -0 "$job" 2>/dev/null; do
  wait "$job" || status=$?
done
exit "$status"
