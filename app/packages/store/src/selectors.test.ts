import {
  type BasePlaneView,
  composeView,
  EMPTY_VIEW,
  EMPTY_VIEWS,
  type ErrorView,
  type FeatureView,
  type PartView,
  type Revived,
} from '@purrametric/protocol';
import { change } from '@purrametric/protocol/testing';
import { describe, expect, it } from 'vitest';

import type { Connection } from './app-store';
import { type Mode, MODEL_MODE, type PreviewState } from './mode';
import { basePlanesOf, isSurfaceSketch, markedErrors, surfaceSketchOfRegion } from './selectors';

describe('basePlanesOf', () => {
  it('gives the base planes of the handshake once the session is ready', () => {
    const basePlanes: readonly Revived<BasePlaneView>[] = [];
    const connection: Connection = { status: 'ready', build: 'test', basePlanes };
    expect(basePlanesOf(connection)).toBe(basePlanes);
  });

  it('gives none before a session is open', () => {
    const states: readonly Connection[] = [
      { status: 'connecting' },
      { status: 'incompatible', kernelVersion: 0 },
      { status: 'unreachable' },
    ];
    for (const connection of states) {
      expect(basePlanesOf(connection)).toEqual([]);
    }
  });
});

/** An error that names an object and has a place. */
function errorAt(object: number): Revived<ErrorView> {
  return { code: 'Operation.Blend.Unclosed', objects: [object], numbers: [], position: [object, 0, 0] };
}

/** A fillet of the tree that built, or failed with an error. */
function fillet(name: number, error: Revived<ErrorView> | null): Revived<FeatureView> {
  return {
    name,
    spec: {
      type: 'fillet',
      sets: [],
      sizeKind: 'radius',
      propagate: true,
      propagatesOver: 'bodyAsRounded',
      overflow: 'byConvexity',
      crossSection: { type: 'circular' },
      transition: 'straight',
    },
    suppressed: false,
    hidden: false,
    consumedBy: null,
    drivers: [],
    status: error === null ? { type: 'ok' } : { type: 'failed', error },
    warnings: [],
  };
}

/** A part of these features. */
function partOf(features: readonly Revived<FeatureView>[]): Revived<PartView> {
  return {
    features,
    rollback: features.length,
    canUndo: false,
    canRedo: false,
    variables: [],
    appearance: { part: null, features: [], faces: [] },
  };
}

/** The mode while fillet 3 is edited with a preview. */
function editing(preview: PreviewState): Mode {
  return {
    kind: 'editFeature',
    draft: {
      target: 3,
      spec: {
        type: 'fillet',
        sets: [],
        sizeKind: 'radius',
        propagate: true,
        propagatesOver: 'bodyAsRounded',
        overflow: 'byConvexity',
        crossSection: { type: 'circular' },
        transition: 'straight',
      },
      awaiting: [],
      previewable: true,
      expressions: [],
      accepted: null,
      previewMode: 'ghost',
      reference: 'Base',
      preview,
    },
  };
}

describe('markedErrors', () => {
  /** A part whose features 2 and 3 failed, each naming a face of its own; feature 1 built. */
  const part = partOf([fillet(1, null), fillet(2, errorAt(20)), fillet(3, errorAt(30))]);

  it('marks nothing in the model while no failed feature is hovered or selected', () => {
    expect(markedErrors({ mode: MODEL_MODE, part, hover: null, selection: [] })).toEqual([]);
    expect(markedErrors({ mode: MODEL_MODE, part, hover: 1, selection: [1, 20] })).toEqual([]);
    expect(markedErrors({ mode: MODEL_MODE, part: null, hover: 2, selection: [3] })).toEqual([]);
  });

  it('marks the error of a failed feature that is hovered, and of one that is selected', () => {
    expect(markedErrors({ mode: MODEL_MODE, part, hover: 2, selection: [] })).toEqual([errorAt(20)]);
    expect(markedErrors({ mode: MODEL_MODE, part, hover: null, selection: [3] })).toEqual([errorAt(30)]);
  });

  it('marks the errors of all failed features looked at, each once, in the order of the part', () => {
    expect(markedErrors({ mode: MODEL_MODE, part, hover: 2, selection: [3, 2, 1] })).toEqual([
      errorAt(20),
      errorAt(30),
    ]);
  });

  it('marks the error of the preview while a feature is edited, not those of hovered or selected features', () => {
    const shown: PreviewState = {
      status: 'shown',
      changedObjects: [],
      feature: fillet(3, errorAt(31)),
      parameters: [],
      connectors: null,
      instances: [],
      seedParameters: [],
      fillet: null,
      curve: null,
      freeform: null,
      manipulator: null,
    };
    expect(markedErrors({ mode: editing(shown), part, hover: 2, selection: [2] })).toEqual([errorAt(31)]);
    // The answer stays in view while the next preview is pending, and its error with it.
    const pending: PreviewState = { status: 'pending', previous: shown };
    expect(markedErrors({ mode: editing(pending), part, hover: null, selection: [] })).toEqual([errorAt(31)]);
  });

  it('marks the error of a refused preview as the page shows it, the objects it names with their place', () => {
    const refused: PreviewState = { status: 'refused', error: { type: 'refused', error: errorAt(31) } };
    expect(markedErrors({ mode: editing(refused), part, hover: 2, selection: [2] })).toEqual([errorAt(31)]);
    expect(
      markedErrors({ mode: editing({ status: 'pending', previous: refused }), part, hover: null, selection: [] }),
    ).toEqual([errorAt(31)]);
  });

  it('marks nothing while the previewed feature builds, has no answer yet or is refused without objects', () => {
    const built: PreviewState = {
      status: 'shown',
      changedObjects: [],
      feature: fillet(3, null),
      parameters: [],
      connectors: null,
      instances: [],
      seedParameters: [],
      fillet: null,
      curve: null,
      freeform: null,
      manipulator: null,
    };
    const unsupported: PreviewState = { status: 'refused', error: { type: 'unsupported', code: 'Edit' } };
    for (const preview of [built, unsupported, { status: 'none' } as const]) {
      expect(markedErrors({ mode: editing(preview), part, hover: 2, selection: [2] })).toEqual([]);
    }
  });

  it('marks nothing while a sketch is open', () => {
    expect(markedErrors({ mode: { kind: 'sketch', feature: 1 }, part, hover: 2, selection: [3] })).toEqual([]);
  });
});

/** A feature of the tree named `name` with `spec`, computed. */
function row(name: number, spec: Revived<FeatureView>['spec']): Revived<FeatureView> {
  return {
    name,
    spec,
    suppressed: false,
    hidden: false,
    consumedBy: null,
    drivers: [],
    status: { type: 'ok' },
    warnings: [],
  };
}

/** A sketch of the view named `feature` with a region named `region`. */
function sketchWithRegion(feature: number, region: number) {
  return {
    feature,
    pieces: [],
    frame: { origin: [0, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] } as const,
    curves: [],
    points: [],
    regions: [
      {
        name: region,
        positions: new Float32Array(0),
        triangles: new Uint32Array(0),
        inSketchProfile: false,
        laid: null,
      },
    ],
  };
}

describe('the Surface Sketches of the part', () => {
  const part: Revived<PartView> = {
    features: [
      row(20, { type: 'surfaceSketch', faces: [1], origin: { type: 'near', face: 0, point: [0, 0, 0] } }),
      row(30, { type: 'sketch', placement: { type: 'base', plane: 'Top' }, flip: false }),
    ],
    rollback: 2,
    canUndo: false,
    canRedo: false,
    variables: [],
    appearance: { part: null, features: [], faces: [] },
  };
  const views = {
    ...EMPTY_VIEWS,
    Main: composeView(EMPTY_VIEW, change({ sketches: [sketchWithRegion(20, 21), sketchWithRegion(30, 31)] })),
  };
  const state = { mode: MODEL_MODE, views, part };

  it('are the features that lie on Faces', () => {
    expect(isSurfaceSketch(state, 20)).toBe(true);
    expect(isSurfaceSketch(state, 30)).toBe(false);
    expect(isSurfaceSketch({ part: null }, 20)).toBe(false);
  });

  it('hold the regions of their own, not those of a sketch in a plane', () => {
    expect(surfaceSketchOfRegion(state, 21)).toBe(20);
    expect(surfaceSketchOfRegion(state, 31)).toBeNull();
    expect(surfaceSketchOfRegion(state, 20)).toBeNull();
  });
});
