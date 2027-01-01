import { availableParallelism } from 'node:os';

import { defineConfig } from 'vitest/config';

/**
 * How long a test and each of its hooks may take, in ms: a bound for one that hangs. What a test does takes as long as
 * the load of the machine makes it, and the gate runs the tests beside the compilers of the kernel; a minute leaves
 * room for that, as in the end-to-end tests.
 */
const TEST_TIMEOUT = 60_000;

/**
 * The most files whose tests run at a time for the memory: everything runs under a limit of 6 GiB, and a worker with
 * its environment of the browser takes up to about 0.25 GiB, so ten take less than half of the limit. More of them end
 * no sooner: each worker loads the modules of the app anew.
 */
const WORKERS_FOR_MEMORY = 10;

/** How many files run at a time: one per thread of the processors, at most `WORKERS_FOR_MEMORY`. */
const WORKERS = Math.min(availableParallelism(), WORKERS_FOR_MEMORY);

export default defineConfig({
  test: {
    maxWorkers: WORKERS,
    testTimeout: TEST_TIMEOUT,
    hookTimeout: TEST_TIMEOUT,
    // Styles are left empty in the tests, except where a test reads one as text.
    css: { include: [/\.css\?raw$/] },
    include: [
      'packages/*/src/**/*.test.ts',
      'packages/*/src/**/*.test.tsx',
      'apps/*/src/**/*.test.ts',
      'apps/*/server/**/*.test.ts',
    ],
  },
});
