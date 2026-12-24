// The end-to-end tests: the web app in headless Chromium against the real kernel, natively behind the debug server
// (project `native`, `npm run e2e`) or as WebAssembly in a web worker (project `wasm`, `npm run e2e:wasm`, which builds
// the kernel's module first). The configuration starts both servers through the same script a developer uses
// (`npm run dev:native`), on ports of their own, with the app built for the tests (`--built`): optimized as for
// production, React included, with the app on the window for the tests to read.
//
// Every worktree of the repository has ports of its own, and a run starts its servers itself, always: it tests the code
// of the worktree it runs in and nothing else, whatever runs in another one at the same time. A server that is left on
// its ports ends the run with a message that names the port.
//
// Every test has a page of its own and shares nothing with another one. Several pages run at a time, each with its own
// kernel: a WebAssembly instance in its worker, or a session of the debug server, which handles the requests of
// different sessions side by side.
import { createHash } from 'node:crypto';
import { availableParallelism } from 'node:os';

import { defineConfig, devices } from '@playwright/test';

import type { TestOptions } from './e2e/fixtures';

/**
 * The first of the ports of the tests: away from those of a developer's servers (7001 and 5173), and below the ports the
 * system gives to outgoing connections (from 32768 on Linux).
 */
const FIRST_PORT = 20_000;

/** How many pairs of ports the worktrees share out among them: enough that two of them hardly get the same. */
const PORT_PAIRS = 5000;

/** The pair of ports of this worktree, by its path, so that it is the same in every process of a run and in every run. */
const PORT_PAIR =
  createHash('sha256')
    .update(import.meta.dirname)
    .digest()
    .readUInt32BE() % PORT_PAIRS;

/** The port of the kernel's debug server in the tests. */
const KERNEL_PORT = FIRST_PORT + 2 * PORT_PAIR;

/** The port of the web app in the tests. */
const WEB_PORT = KERNEL_PORT + 1;

/**
 * How long a test may take, in ms: drawing, extruding, previewing, saving and opening in a browser whose WebGL runs on
 * the processor (SwiftShader) takes seconds; a minute leaves room on a loaded machine.
 */
const TEST_TIMEOUT = 60_000;

/**
 * How long an assertion waits for what it expects, in ms: `0` is no bound of its own, so that only the test's timeout
 * bounds it. What a test waits for (the kernel's answer, a module compiled, a draw) takes as long as the work and the
 * load of the machine make it, not a time that belongs to the assertion; a page that never shows it still fails the
 * test.
 */
const ASSERTION_TIMEOUT = 0;

/**
 * How long the servers may take to start, in ms: the first start compiles the debug server (about a minute on a cold
 * build cache).
 */
const SERVER_TIMEOUT = 300_000;

/**
 * The most pages that run at a time for the memory: everything runs under a limit of 6 GiB, a page with its share of
 * the browser takes up to about 0.65 GiB at its peak, and a quarter of the limit stays free for runs whose largest
 * pages meet.
 */
const PAGES_FOR_MEMORY = 6;

/**
 * The threads of the processors a page takes: two, as a page renders WebGL on the processor (SwiftShader, on threads
 * of its own) and its kernel answers beside it; with more pages than half of the threads the pages wait for each
 * other's rendering and end no sooner.
 */
const THREADS_PER_PAGE = 2;

/** How many pages run at a time: one per `THREADS_PER_PAGE` threads, at least one and at most `PAGES_FOR_MEMORY`. */
const PAGES_AT_A_TIME = Math.max(1, Math.min(Math.floor(availableParallelism() / THREADS_PER_PAGE), PAGES_FOR_MEMORY));

export default defineConfig<TestOptions>({
  testDir: './e2e',
  timeout: TEST_TIMEOUT,
  fullyParallel: true,
  workers: PAGES_AT_A_TIME,
  expect: { timeout: ASSERTION_TIMEOUT },
  reporter: 'list',
  use: {
    ...devices['Desktop Chrome'],
    baseURL: `http://localhost:${WEB_PORT}`,
    locale: 'en-US',
    // The camera and the UI reach a new state at once, as for a user who asked the system to reduce motion; a test of
    // a motion itself asks for it.
    reducedMotion: 'reduce',
    // WebGL 2 without a GPU: ANGLE on SwiftShader, which headless Chromium only enables when asked. The page itself is
    // composited in software, as Chromium does on a machine without a GPU: SwiftShader then runs only the viewer's
    // WebGL, not also the compositing of every frame and every screenshot, which took most of the CPU of a test.
    launchOptions: {
      args: [
        '--use-angle=swiftshader',
        '--enable-unsafe-swiftshader',
        '--ignore-gpu-blocklist',
        '--disable-gpu-compositing',
      ],
    },
    // A failed test keeps the trace of its actions: each with its call, its stack, its duration and its error, beside
    // the page's console and its requests. Every test records it, passing or not, so it records no picture: no copy of
    // the DOM before and after every action and no screencast of every frame, which the browser would make for every
    // test. Where a failure needs them, `--trace on` records them for a run of that test. The failure's report holds
    // the page's accessibility tree as it was when the test failed.
    trace: { mode: 'retain-on-failure', snapshots: false, screenshots: false },
  },
  projects: [
    { name: 'wasm', use: { kernel: 'wasm' } },
    { name: 'native', use: { kernel: 'http' } },
  ],
  webServer: {
    command: `node scripts/dev-native.mjs --built --kernel-port ${KERNEL_PORT} --web-port ${WEB_PORT}`,
    url: `http://localhost:${WEB_PORT}`,
    // A server that runs already may serve the code of another worktree, or this one's from before.
    reuseExistingServer: false,
    timeout: SERVER_TIMEOUT,
    stdout: 'ignore',
    stderr: 'pipe',
  },
});
