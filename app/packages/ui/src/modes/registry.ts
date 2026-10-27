// The registry of modes: per kind of mode the controller of the 3D view, the page of the feature settings and the
// commands that end it. The frame knows no single mode, only this registry.
import type { Mode } from '@purrametric/store';
import type { ComponentType } from 'react';

import type { ControllerDependencies, ModeController } from './controller';
import { FeaturePage } from './feature-page';
import type { ModeConfirmation, ModePageProps } from './mode';
import { featureController, modelController } from './model-controller';
import { ModelPage } from './model-page';
import { sketchController } from './sketch/sketch-controller';
import { SketchColumn } from './sketch/sketch-page';

/** A mode in the UI. */
export interface ModeModule {
  /**
   * Creates the controller of the 3D view in the mode.
   *
   * # Preconditions
   * The store is in the mode.
   */
  createController(dependencies: ControllerDependencies): ModeController;
  /** The page of the feature settings in the mode. */
  readonly Page: ComponentType<ModePageProps>;
  /** The commands that end the mode, shown on its page and in the corner of the 3D view; none in the model. */
  readonly confirmation: ModeConfirmation | null;
}

/** The module of every kind of mode. */
export const MODES: { readonly [K in Mode['kind']]: ModeModule } = {
  model: { createController: modelController, Page: ModelPage, confirmation: null },
  editFeature: {
    createController: featureController,
    Page: FeaturePage,
    confirmation: { ok: 'commitFeature', cancel: 'cancelFeature' },
  },
  sketch: {
    createController: sketchController,
    Page: SketchColumn,
    confirmation: { ok: 'finishSketch', cancel: 'cancelSketch' },
  },
};
