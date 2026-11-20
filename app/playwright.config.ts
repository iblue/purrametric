// The end-to-end tests: the web app in headless Chromium against the real kernel, once as WebAssembly in a web worker
// and once natively behind the debug server. `npm run e2e` builds the kernel's module first; the configuration starts
// both servers through the same script a developer uses (`npm run dev:native`), on ports of their own.
//
// Every test has a page of its own and shares nothing with another one. With the kernel as WebAssembly several pages
// run at a time, each with its own kernel; behind the debug server one page runs at a time.
import { defineConfig, devices } from '@playwright/test';

import type { KernelOption } from './e2e/fixtures';

/** The port of the kernel's debug server in the tests: away from its default (7001), so that tests run beside it. */
const KERNEL_PORT = 7101;

/** The port of the web app in the tests: away from Vite's default (5173), for the same reason. */
const WEB_PORT = 5273;

/**
 * How long a test may take, in ms: drawing, extruding, previewing, saving and opening in a browser whose WebGL runs on
 * the processor (SwiftShader) takes seconds; a minute leaves room on a loaded machine.
 */
const TEST_TIMEOUT = 60_000;

/**
 * How long the servers may take to start, in ms: the first start compiles the debug server (about a minute on a cold
 * build cache).
 */
const SERVER_TIMEOUT = 300_000;

/**
 * How many pages run at a time, as a share of the processors of the machine. A page renders WebGL on the processor
 * (SwiftShader) and compiles and runs its kernel beside it, so pages share the processors: with a quarter of them as
 * pages the tests take about half the time of one page at a time; with half of them the timed previews leave their
 * budget and tests run into their timeouts.
 */
const PAGES_AT_A_TIME = '25%';

/**
 * How many pages talk to the debug server at a time: it handles one request at a time, so a page would wait for the
 * requests of every other one, beyond what its tests wait for.
 */
const NATIVE_PAGES_AT_A_TIME = 1;

export default defineConfig<KernelOption>({
  testDir: './e2e',
  timeout: TEST_TIMEOUT,
  fullyParallel: true,
  workers: PAGES_AT_A_TIME,
  reporter: 'list',
  use: {
    ...devices['Desktop Chrome'],
    baseURL: `http://localhost:${WEB_PORT}`,
    locale: 'en-US',
    // WebGL 2 without a GPU: ANGLE on SwiftShader, which headless Chromium only enables when asked.
    launchOptions: { args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader', '--ignore-gpu-blocklist'] },
    trace: 'retain-on-failure',
  },
  projects: [
    { name: 'wasm', use: { kernel: 'wasm' } },
    { name: 'native', use: { kernel: 'http' }, workers: NATIVE_PAGES_AT_A_TIME },
  ],
  webServer: {
    command: `node scripts/dev-native.mjs --kernel-port ${KERNEL_PORT} --web-port ${WEB_PORT}`,
    url: `http://localhost:${WEB_PORT}`,
    reuseExistingServer: !process.env['CI'],
    timeout: SERVER_TIMEOUT,
    stdout: 'ignore',
    stderr: 'pipe',
  },
});
