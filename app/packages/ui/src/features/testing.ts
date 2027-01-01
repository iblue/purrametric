// What the tests of the feature modules share: an app whose part has sketches of both kinds, shown with a curve and a
// region each. Imported by tests only.
import { composeView, EMPTY_VIEW, type FeatureSpec, type Revived } from '@purrametric/protocol';
import { change } from '@purrametric/protocol/testing';
import { type AppState, createApp, memoryFonts, memoryLibrary } from '@purrametric/store';
import { ScriptedTransport } from '@purrametric/kernel-client/testing';

import { SPEC_NAMES, SPEC_NUMBERS } from './registry';

/** The name of the Surface Sketch of `stateWithSketches`. */
export const SURFACE_SKETCH = 20;
/** The name of the curve of the Surface Sketch. */
export const SURFACE_CURVE = 21;
/** The name of the region of the Surface Sketch. */
export const SURFACE_REGION = 22;
/** The name of the sketch in a plane of `stateWithSketches`. */
export const PLANAR_SKETCH = 30;
/** The name of the curve of the sketch in a plane. */
export const PLANAR_CURVE = 31;
/** The name of the region of the sketch in a plane. */
export const PLANAR_REGION = 32;
/** The name of the Face the Surface Sketch lies on. */
export const FACE = 1;

/** A computed feature of the tree named `name` with `spec`. */
export function featureRow(name: number, spec: Revived<FeatureSpec>) {
  return {
    name,
    spec,
    suppressed: false,
    hidden: false,
    consumedBy: null,
    drivers: [],
    status: { type: 'ok' as const },
    warnings: [],
  };
}

/**
 * The state of an app whose part has a Surface Sketch and a sketch in a plane, each shown with a curve and a region,
 * and `selection` selected; without the Surface Sketch where `surface` is false.
 */
export function stateWithSketches(selection: readonly number[], surface = true): AppState {
  const initial = createApp({
    transport: new ScriptedTransport(() => ({ kind: 'transport', failure: 'unreachable' })),
    storage: null,
    library: memoryLibrary(() => 0),
    fonts: memoryFonts(),
    now: () => 0,
    specNames: SPEC_NAMES,
    specNumbers: SPEC_NUMBERS,
    earlier: null,
  }).store.getState();
  const empty = new Float32Array(0);
  const frame = { origin: [0, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] } as const;
  const shown = (feature: number, curve: number, region: number) => ({
    feature,
    regionGaps: [],
    pieces: [],
    frame,
    points: [],
    curves: [{ entity: curve, curve: 'circle' as const, polylines: [empty], middle: [0, 0, 0] as const }],
    regions: [
      {
        name: region,
        positions: empty,
        triangles: new Uint32Array(0),
        inSketchProfile: false,
        startsReversed: false,
        laid: null,
      },
    ],
  });
  const main = composeView(
    EMPTY_VIEW,
    change({
      reset: true,
      sketches: [
        ...(surface ? [shown(SURFACE_SKETCH, SURFACE_CURVE, SURFACE_REGION)] : []),
        shown(PLANAR_SKETCH, PLANAR_CURVE, PLANAR_REGION),
      ],
    }),
  );
  const surfaceSketch = featureRow(SURFACE_SKETCH, {
    type: 'surfaceSketch',
    faces: [FACE],
    origin: { type: 'near', face: 0, point: [0, 0, 0] },
  });
  const planar = featureRow(PLANAR_SKETCH, { type: 'sketch', placement: { type: 'base', plane: 'Top' }, flip: false });
  const part = {
    features: surface ? [surfaceSketch, planar] : [planar],
    rollback: surface ? 2 : 1,
    canUndo: false,
    canRedo: false,
    variables: [],
    appearance: { part: null, features: [], faces: [] },
  };
  return { ...initial, views: { ...initial.views, Main: main }, part, selection };
}
