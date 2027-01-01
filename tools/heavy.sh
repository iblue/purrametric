#!/usr/bin/env bash
# Runs a heavy job: a command that compiles more than a crate or two, or that runs all tests. One heavy job runs at a
# time on the machine, whatever worktree it belongs to; the next one waits for its turn. A machine with room for more
# has their number in the file `JOBS_FILE`, which belongs to the machine and not to the repository.
#
#     tools/heavy.sh <command> [argument…]                 # e.g. tools/heavy.sh cargo nextest run -p pm-operations
#     tools/heavy.sh --own-limits <command> [argument…]    # a job that starts its own steps, each under a limit
#     tools/heavy.sh --alone <command> [argument…]         # a job beside which no other one runs, on any machine
#     tools/heavy.sh --memory 16 <command> [argument…]     # a job that may take so many GiB instead of the usual
#
# The job runs in a scope of its own that may take `MEMORY_LIMIT_GB`, so that one that runs away ends alone instead of
# taking the machine with it, and with `COMPILERS` compilers side by side unless the caller sets `CARGO_BUILD_JOBS`.
# With `--own-limits` the job itself gets no limit: it gives one to each of its steps (`tools/gate.sh`), and `--memory`
# says what the largest of them may take. A job starts once its memory is free.
#
# Called from within a heavy job it runs the command at once, as a part of that job. The first turn is the lock of a
# file that `flock <file> <command>` takes as well, so a job started that way counts as one too. The jobs that wait
# get their turn in the order in which they came; one that runs alone lets no later one pass.
#
# Ends with the status of the command. A signal that ends this script ends the command first.

set -euo pipefail

# The file whose lock is the first turn; the second is that of `$LOCK.2`, and so on. One set for the machine, not one
# per worktree: they share the memory.
readonly LOCK=/tmp/purrametric-build.lock

# The file whose lock the first of the waiting jobs holds until it has its turn.
readonly DOOR=$LOCK.door

# The file with the number of heavy jobs that may run at a time on this machine; without it, one. The machine needs
# `MEMORY_LIMIT_GB` for each of them besides `RESERVE_GB`, and should have `COMPILERS` processors for each.
readonly JOBS_FILE=${XDG_CONFIG_HOME:-$HOME/.config}/purrametric/heavy-jobs

# How often the first of the waiting jobs looks for a free turn where there are several, in seconds: `flock` waits for
# one file only.
readonly TURN_POLL=1

# The memory of a job without `--memory`, in GiB: what every command of the repository may take.
readonly MEMORY_LIMIT_GB=8

# The memory that stays free for everything else on the machine when a job starts, in GiB: the editor, the browser and
# the commands that are not heavy jobs. A choice.
readonly RESERVE_GB=12

# How often the job looks whether that memory is free, in seconds.
readonly MEMORY_POLL=5

# The compilers side by side: the large crates take 1 to 2.7 GiB each, and five of them stay within the memory of a job
# where eight do not. A crate that takes more is built alone (`tools/build_kernel_tests.sh`).
readonly COMPILERS=5

own_limits=
alone=
memory=$MEMORY_LIMIT_GB
while [[ ${1:-} == --* ]]; do
  case $1 in
    --own-limits) own_limits=1 ;;
    --alone) alone=1 ;;
    --memory)
      memory=${2:-}
      if [[ $memory =~ ^[1-9][0-9]*$ ]]; then shift; else set --; fi
      ;;
    *) set -- ;;
  esac
  (($# == 0)) || shift
done
if (($# == 0)); then
  echo "usage: tools/heavy.sh [--own-limits] [--alone] [--memory <GiB>] <command> [argument…]" >&2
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

jobs_at_a_time=1
if [[ -e $JOBS_FILE ]]; then
  jobs_at_a_time=$(<"$JOBS_FILE")
  if [[ ! $jobs_at_a_time =~ ^[1-9][0-9]?$ ]]; then
    echo "heavy: $JOBS_FILE does not hold a number of jobs from 1 to 99" >&2
    exit 2
  fi
fi

# The descriptors of the turns this job holds.
turns=()

# Takes the turn of the number `$1` if it is free, or waits for it with `$2` = wait. Fails if it is not free.
take_turn() {
  local file=$LOCK turn
  (($1 == 1)) || file=$LOCK.$1
  exec {turn}>>"$file"
  if [[ ${2:-} == wait ]]; then
    flock "$turn"
  elif ! flock --nonblock "$turn"; then
    exec {turn}>&-
    return 1
  fi
  turns+=("$turn")
}

# Takes a turn that is free. Fails if there is none.
take_any_turn() {
  local number
  for ((number = 1; number <= jobs_at_a_time; number++)); do
    take_turn "$number" && return 0
  done
  return 1
}

exec {door}>>"$DOOR"
if ! flock --nonblock "$door"; then
  echo "heavy: waiting behind another job that waits" >&2
  flock "$door"
fi
if [[ -n $alone ]]; then
  echo "heavy: waiting until no other heavy job runs on this machine" >&2
  for ((number = 1; number <= jobs_at_a_time; number++)); do
    take_turn "$number" wait
  done
elif ! take_any_turn; then
  echo "heavy: waiting for a heavy job on this machine to end" >&2
  until take_any_turn; do
    sleep "$TURN_POLL"
  done
fi
exec {door}>&-

if (($(available_gb) < memory + RESERVE_GB)); then
  echo "heavy: waiting for $((memory + RESERVE_GB)) GiB of free memory" >&2
  while (($(available_gb) < memory + RESERVE_GB)); do
    sleep "$MEMORY_POLL"
  done
fi

export PURRAMETRIC_HEAVY_JOB=1
export CARGO_BUILD_JOBS=${CARGO_BUILD_JOBS:-$COMPILERS}
if [[ -z $own_limits ]]; then
  run=(systemd-run --user --scope --quiet -p MemoryMax="${memory}G" "${run[@]}")
fi

# The locks are closed for the command: a process it leaves behind would keep the turn for good.
(
  for turn in "${turns[@]}"; do
    exec {turn}>&-
  done
  exec "${run[@]}"
) <&0 &
job=$!
trap 'kill "$job" 2>/dev/null || true' INT TERM HUP
status=0
wait "$job" || status=$?
# A signal ends the wait before the command has ended: the turn ends with the command.
while kill -0 "$job" 2>/dev/null; do
  wait "$job" || status=$?
done
exit "$status"
