#!/usr/bin/env bash
# The tests of the kernel in one call: every test (`cargo nextest run --workspace`) and every example of the doc
# comments (`cargo test --workspace --doc`), side by side after one build.
#
# The first step builds the tests and the libraries in the profile of the tests, with the features of the whole
# workspace (`tools/build_kernel_tests.sh`). Both runs then build nothing: nextest runs the built tests on every thread,
# and the doc tests compile and run the examples of one crate after the other against the built libraries, on about one
# thread, beside the tests.
# A build of the kernel's crates holds cargo's lock of the build directory; running tests holds none, so the two calls
# do not wait for each other.
#
#     tools/kernel_tests.sh       # from anywhere in the repository
#
# The run is a heavy job (`tools/heavy.sh`): it waits for its turn on the machine.
#
# Every test runs, also after one has failed: a run names all that fail.
#
# Shows the output of the tests as they run and that of the doc tests once both are done. Exits with a status other
# than 0 if the build, the tests or the doc tests fail, after both runs are done. Takes no arguments: it checks
# everything; a part of the tests runs with cargo directly.

set -euo pipefail

if (($# > 0)); then
  echo "usage: tools/kernel_tests.sh (no arguments)" >&2
  exit 2
fi

tools=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
if [[ -z ${PURRAMETRIC_HEAVY_JOB:-} ]]; then
  exec "$tools/heavy.sh" "$tools/kernel_tests.sh"
fi

"$tools/build_kernel_tests.sh"

cd "$tools/../kernel"

doc_output=$(mktemp)
cargo test --workspace --doc >"$doc_output" 2>&1 &
doc_tests=$!
trap 'kill "$doc_tests" 2>/dev/null || true; rm -f "$doc_output"' EXIT

tests_status=0
cargo nextest run --workspace --no-fail-fast || tests_status=$?
doc_status=0
wait "$doc_tests" || doc_status=$?

echo
echo "cargo test --workspace --doc:"
cat "$doc_output"

if ((tests_status != 0)); then
  echo "error: the tests failed" >&2
fi
if ((doc_status != 0)); then
  echo "error: the doc tests failed" >&2
fi
if ((tests_status != 0 || doc_status != 0)); then
  exit 1
fi
