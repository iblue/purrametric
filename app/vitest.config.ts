import { defineConfig } from 'vitest/config';

/**
 * How long a test and each of its hooks may take, in ms: a bound for one that hangs. What a test does takes as long as
 * the load of the machine makes it, and the gate runs the tests beside the compilers of the kernel; a minute leaves
 * room for that, as in the end-to-end tests.
 */
const TEST_TIMEOUT = 60_000;

export default defineConfig({
  test: {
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
