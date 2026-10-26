// The controller of each mode.
import type { Mode } from '@purrametric/store';

import type { ControllerDependencies, ModeController } from './controller';
import { featureController, modelController } from './model-controller';
import { sketchController } from './sketch/sketch-controller';

/**
 * Creates the controller of a mode.
 *
 * # Preconditions
 * The store is in `mode`.
 */
export function createController(mode: Mode['kind'], dependencies: ControllerDependencies): ModeController {
  switch (mode) {
    case 'model':
      return modelController(dependencies);
    case 'editFeature':
      return featureController(dependencies);
    case 'sketch':
      return sketchController(dependencies);
  }
}
