// The build of the web app. In development the native kernel's debug server answers `/api` (with `?kernel=http`);
// the WebAssembly kernel is served from `public/kernel`.
import { defineConfig } from 'vite';

/** Where the native kernel's debug server listens. */
const KERNEL_SERVER = 'http://127.0.0.1:7001';

export default defineConfig({
  server: {
    proxy: { '/api': KERNEL_SERVER },
  },
  worker: {
    format: 'es',
  },
});
