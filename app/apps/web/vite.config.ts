// The build of the web app. In development the native kernel's debug server answers `/api` (with `?kernel=http`);
// the WebAssembly kernel is served from `public/kernel`, where `npm run build:kernel` puts it.
import { defineConfig } from 'vite';

/**
 * The port of the native kernel's debug server: its default port, unless the environment variable names another
 * (the script that starts both servers sets it, e.g. for the end-to-end tests next to a running development server).
 */
const KERNEL_PORT = process.env['PM_KERNEL_PORT'] ?? '7001';

/** Where the native kernel's debug server listens. */
const KERNEL_SERVER = `http://127.0.0.1:${KERNEL_PORT}`;

export default defineConfig({
  server: {
    proxy: { '/api': KERNEL_SERVER },
  },
  worker: {
    format: 'es',
  },
});
