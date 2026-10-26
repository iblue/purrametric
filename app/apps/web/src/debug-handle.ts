// The app as a property of the window in development builds: for inspecting the store from the browser's console, and
// for the end-to-end tests, which check what the kernel reported (the part, the views) instead of pixels. Production
// builds leave it out.
import type { App } from '@purrametric/store';

/** What the window holds in development builds: the app. */
export type DevelopmentHandle = App;

declare global {
  interface Window {
    /** The app, in development builds only. */
    purrametric?: DevelopmentHandle;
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
