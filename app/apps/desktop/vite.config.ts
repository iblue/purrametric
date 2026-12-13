// The build of the desktop app's page: the UI the desktop shell (`desktop/` in the repository) shows in its webview,
// talking to the kernel in the shell's process. It has none of the web app's tools of the development server (debug
// bridge, part tests, bug reports, documentation) and does not carry the kernel as WebAssembly. The fonts come from the
// public directory the apps share. The application's version is the web app's: both are one application. The page
// learns the build it belongs to as `PM_BUILD`.
import { join } from 'node:path';

import react from '@vitejs/plugin-react';
import { defineConfig } from 'vite';

import { appBuild, packageVersion } from '../web/server/build-info.ts';

/** The repository the app is built from, whose commit the build names. */
const REPOSITORY = join(import.meta.dirname, '..', '..', '..');

/** The files every app serves as they are, at the root of its address: the bundled fonts. */
const PUBLIC = join(import.meta.dirname, '..', '..', 'public');

/**
 * The port of the development server that the desktop shell loads while it is developed (`cargo tauri dev`, which
 * names the same port in its configuration): next to the web app's (Vite's default 5173), so that both run side by
 * side.
 */
const DEV_PORT = 5174;

/** The build of the application: the version of the web app's package, the commit of the repository, and now. */
const BUILD = appBuild(REPOSITORY, packageVersion(join(import.meta.dirname, '..', 'web', 'package.json')), Date.now());

export default defineConfig({
  define: { PM_BUILD: JSON.stringify(BUILD) },
  publicDir: PUBLIC,
  plugins: [react()],
  server: { port: DEV_PORT, strictPort: true },
});
