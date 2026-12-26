#!/usr/bin/env bash
# Builds every test of the kernel with the libraries they need, in the profile of the tests and with the features of the
# whole workspace, and runs none.
#
#     tools/build_kernel_tests.sh       # from anywhere in the repository
#
# The crates of `BUILT_ALONE` come first, one after the other, so that no other compiler takes memory beside the one
# that needs most of what a job may take. What they need is built with the features it has in the whole workspace, so
# the build of the rest finds it done.
#
# The build is a heavy job (`tools/heavy.sh`): it waits for its turn on the machine, unless it is a part of one.
#
# Exits with a status other than 0 if a build fails, at the first that does. Takes no arguments: it builds everything.

set -euo pipefail

# The crates whose tests are built with nothing beside them. The tests of `pm-operations` take 5.4 GiB with five
# compilers, two thirds of the 8 GiB of a job: with two other large crates beside them the job runs out of memory.
readonly BUILT_ALONE=(pm-operations)

if (($# > 0)); then
  echo "usage: tools/build_kernel_tests.sh (no arguments)" >&2
  exit 2
fi

tools=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
if [[ -z ${PURRAMETRIC_HEAVY_JOB:-} ]]; then
  exec "$tools/heavy.sh" "$tools/build_kernel_tests.sh"
fi

cd "$tools/../kernel"

for crate in "${BUILT_ALONE[@]}"; do
  cargo nextest run -p "$crate" --no-run
done
cargo nextest run --workspace --no-run
