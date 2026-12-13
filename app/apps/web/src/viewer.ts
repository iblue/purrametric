// The 3D view of the web app: the viewer, or none where the browser cannot run it, handed to the end-to-end tests.
import type { ViewerFactory } from '@purrametric/ui';
import { availableViewer } from '@purrametric/viewer';

import { exposeViewer } from './debug-handle';

/**
 * Creates the viewer, or none without WebGL 2; the UI then shows that the 3D view is unavailable.
 *
 * # Errors
 * Any other error of the viewer is a bug and propagates.
 */
export const createWebViewer: ViewerFactory = (canvases, settings) => {
  const viewer = availableViewer(canvases, settings);
  if (viewer !== null) {
    exposeViewer(viewer);
  }
  return viewer;
};
