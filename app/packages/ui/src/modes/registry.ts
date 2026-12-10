// The registry of modes: per kind of mode the controller of the 3D view, the page of the feature settings, the
// commands that end it and those it offers in the corner of the 3D view. The frame knows no single mode, only this
// registry.
import type { Mode } from '@purrametric/store';
import type { ComponentType } from 'react';

import { assemblyController } from '../assembly/controller';
import { AssemblyPageColumn } from '../assembly/page';
import type { CommandContext } from '../commands/command';
import type { CommandTab } from '../ui-store';
import type { ControllerDependencies, ModeController } from './controller';
import { FeaturePage } from './feature-page';
import type { ModeConfirmation, ModePageProps } from './mode';
import { featureController, modelController } from './model-controller';
import { ModelPage } from './model-page';
import { sketchController } from './sketch/sketch-controller';
import { SketchColumn } from './sketch/sketch-page';
import { subdController } from './subd/subd-controller';
import { SubdColumn } from './subd/subd-page';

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
  /** The commands the corner of the 3D view shows below those that end the mode, as `context` has the mode. */
  readonly cornerCommands: (context: CommandContext) => readonly string[];
  /**
   * The tab of the command toolbar that comes forward while the mode is open, and gives way to the tab of features the
   * user worked on when it ends; none for a mode that has no tab of its own.
   */
  readonly tab: CommandTab | null;
}

/** The module of every kind of mode. */
export const MODES: { readonly [K in Mode['kind']]: ModeModule } = {
  model: {
    createController: modelController,
    Page: ModelPage,
    confirmation: null,
    cornerCommands: () => [],
    tab: null,
  },
  editFeature: {
    createController: featureController,
    Page: FeaturePage,
    confirmation: { ok: 'commitFeature', cancel: 'cancelFeature' },
    cornerCommands: () => [],
    tab: null,
  },
  sketch: {
    createController: sketchController,
    Page: SketchColumn,
    confirmation: { ok: 'finishSketch', cancel: 'cancelSketch' },
    // A Surface Sketch is shown on its Faces or in the flat: the one command that leads from where it is to the other.
    cornerCommands: ({ state, uiState }) =>
      state.sketch?.surface == null ? [] : [uiState.unwrapped === null ? 'unwrap' : 'wrap'],
    tab: 'sketch',
  },
  subd: {
    createController: subdController,
    Page: SubdColumn,
    confirmation: { ok: 'finishSubd', cancel: 'cancelSubd' },
    cornerCommands: () => [],
    tab: 'subd',
  },
  assembly: {
    createController: assemblyController,
    Page: AssemblyPageColumn,
    confirmation: { ok: 'applyAssemblyPage', cancel: 'closeAssemblyPage' },
    cornerCommands: () => [],
    tab: 'assembly',
  },
};
