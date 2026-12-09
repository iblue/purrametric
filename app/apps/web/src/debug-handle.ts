// The app as a property of the window in development builds and in the build for the end-to-end tests: for inspecting
// the store from the browser's console, and for the end-to-end tests, which check what the kernel reported (the part,
// the views) instead of pixels. Production builds leave it out.
import type { App } from '@purrametric/store';
import type { Viewer } from '@purrametric/viewer/api';

/**
 * The mode of the build for the end-to-end tests (`vite build --mode e2e`): optimized as a production build, with the
 * app and the viewer on the window.
 */
export const E2E_MODE = 'e2e';

/** What the window holds in development builds and in the build for the end-to-end tests: the app. */
export type AppHandle = App;

declare global {
  interface Window {
    /** The app, in development builds and in the build for the end-to-end tests only. */
    purrametric?: AppHandle;
    /**
     * The 3D view the page created last, in development builds and in the build for the end-to-end tests only: for the
     * tests that need where something is seen.
     */
    purrametricViewer?: Viewer;
  }
}

/** Whether this build puts the app and the viewer on the window: a development build, or the one for the e2e tests. */
function exposes(): boolean {
  return import.meta.env.DEV || import.meta.env.MODE === E2E_MODE;
}

/**
 * Exposes the app on the window if this build exposes it (see `exposes`).
 *
 * # Preconditions
 * Runs in a browser.
 */
export function exposeApp(app: App): void {
  if (exposes()) {
    window.purrametric = app;
  }
}

/**
 * Exposes the 3D view on the window if this build exposes it (see `exposes`), as the tests ask where a point of the
 * model is seen.
 *
 * # Preconditions
 * Runs in a browser.
 */
export function exposeViewer(viewer: Viewer): void {
  if (exposes()) {
    window.purrametricViewer = viewer;
  }
}
