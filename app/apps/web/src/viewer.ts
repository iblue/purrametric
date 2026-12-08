// The 3D view of the web app: the viewer package's factory, adapted to the UI's, which returns none where the browser
// cannot run the viewer instead of throwing.
import type { ViewerFactory } from '@purrametric/ui';
import { createViewer, ViewerUnavailableError } from '@purrametric/viewer';

import { exposeViewerInDevelopment } from './debug-handle';

/**
 * Creates the viewer, or none without WebGL 2; the UI then shows that the 3D view is unavailable.
 *
 * # Errors
 * Any other error of the viewer is a bug and propagates.
 */
export const createWebViewer: ViewerFactory = (canvases, settings) => {
  try {
    const viewer = createViewer(canvases, settings);
    exposeViewerInDevelopment(viewer);
    return viewer;
  } catch (error) {
    if (error instanceof ViewerUnavailableError) {
      return null;
    }
    throw error;
  }
};
