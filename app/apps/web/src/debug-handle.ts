// The app as a property of the window in development builds: for inspecting the store from the browser's console, and
// for the end-to-end tests, which check what the kernel reported (the part, the views) instead of pixels. Production
// builds leave it out.
import type { App } from '@purrametric/store';
import type { Viewer } from '@purrametric/viewer/api';

/** What the window holds in development builds: the app. */
export type DevelopmentHandle = App;

declare global {
  interface Window {
    /** The app, in development builds only. */
    purrametric?: DevelopmentHandle;
    /** The 3D view the page created last, in development builds only: for the tests that need where something is seen. */
    purrametricViewer?: Viewer;
  }
}

/**
 * Exposes the app on the window if this is a development build.
 *
 * # Preconditions
 * Runs in a browser.
 */
export function exposeInDevelopment(app: App): void {
  if (import.meta.env.DEV) {
    window.purrametric = app;
  }
}

/**
 * Exposes the 3D view on the window if this is a development build, as the tests ask where a point of the model is seen.
 *
 * # Preconditions
 * Runs in a browser.
 */
export function exposeViewerInDevelopment(viewer: Viewer): void {
  if (import.meta.env.DEV) {
    window.purrametricViewer = viewer;
  }
}
