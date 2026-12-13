// The build of the web app. In development the native kernel's debug server answers `/api` (with `?kernel=http`);
// the WebAssembly kernel is an asset of the transport (`kernel/`, where `npm run build:kernel` puts it), and the fonts
// are served from the public directory the apps share (`app/public`). With a program in
// `PM_DEBUG_PROGRAM` (set by `npm run dev:native -- --debug`) the development server runs that debug server under gdb
// and offers the debug tools a bridge to it. It also runs the kernel's part tests for the debug tools, writes bug
// reports and serves the documentation of the kernel. The page learns the build it belongs to as `PM_BUILD`.
import { join } from 'node:path';

import react from '@vitejs/plugin-react';
import { defineConfig } from 'vite';

import { appBuild, packageVersion } from './server/build-info.ts';
import { bugReports } from './server/bug-reports.ts';
import { debugBridge } from './server/debug-bridge.ts';
import { docs } from './server/docs.ts';
import { partTests } from './server/part-tests.ts';

/**
 * The port of the native kernel's debug server: its default port, unless the environment variable names another
 * (the script that starts both servers sets it, e.g. for the end-to-end tests next to a running development server).
 */
const KERNEL_PORT = process.env['PM_KERNEL_PORT'] ?? '7001';

/** Where the native kernel's debug server listens. */
const KERNEL_SERVER = `http://127.0.0.1:${KERNEL_PORT}`;

/** The files every app serves as they are, at the root of its address: the bundled fonts. */
const PUBLIC = join(import.meta.dirname, '..', '..', 'public');

/** The kernel's directory: the sources the debug tools show, and where its debug server runs. */
const KERNEL = join(import.meta.dirname, '..', '..', '..', 'kernel');

/** The built documentation of the kernel, below the build output, which git ignores. */
const DOCS = join(KERNEL, 'target', 'walkthroughs');

/** The file the debug bridge saves the breakpoints in, so that they outlive a restart; ignored by git. */
const BREAKPOINTS = join(import.meta.dirname, '.debug', 'breakpoints.json');

/** The debug server to run under gdb, or none. */
const DEBUG_PROGRAM = process.env['PM_DEBUG_PROGRAM'] ?? null;

/** The build of the application: the version of this package, the commit of the repository, and now. */
const BUILD = appBuild(join(KERNEL, '..'), packageVersion(join(import.meta.dirname, 'package.json')), Date.now());

export default defineConfig({
  define: { PM_BUILD: JSON.stringify(BUILD) },
  publicDir: PUBLIC,
  plugins: [
    // Fast Refresh: an edited component is swapped in place, so that the page keeps its part, its mode and its view
    // instead of reloading. An edit of a module that is no component (the store, the viewer) still reloads the page.
    react(),
    debugBridge({
      program: DEBUG_PROGRAM === null ? null : { program: DEBUG_PROGRAM, args: ['--port', KERNEL_PORT], cwd: KERNEL },
      kernel: KERNEL,
      prettyPrinters: process.env['PM_RUST_PRINTERS'] ?? null,
      breakpoints: BREAKPOINTS,
    }),
    partTests({ kernel: KERNEL }),
    bugReports({ repository: join(KERNEL, '..') }),
    docs({ directory: DOCS }),
  ],
  server: {
    proxy: { '/api': KERNEL_SERVER },
  },
  worker: {
    format: 'es',
  },
});
