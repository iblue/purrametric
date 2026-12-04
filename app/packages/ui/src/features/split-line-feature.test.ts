// Tests of the split line page: how a new one starts, when it is complete, what its field takes from the tree and the
// 3D view, and its names.
import { composeView, EMPTY_VIEW, type FeatureSpec, type Revived } from '@purrametric/protocol';
import { change } from '@purrametric/protocol/testing';
import { type AppState, createApp, memoryFonts, memoryLibrary } from '@purrametric/store';
import { ScriptedTransport } from '@purrametric/kernel-client/testing';
import { describe, expect, it } from 'vitest';

import { FEATURES, SPEC_NAMES } from './registry';
import { complete, hasSurfaceSketch, newSplitLine, pickedSurfaceSketch } from './split-line-feature';

const SURFACE_SKETCH = 20;
const SURFACE_CURVE = 21;
const SURFACE_REGION = 22;
const PLANAR_SKETCH = 30;
const PLANAR_CURVE = 31;
const PLANAR_REGION = 32;
const FACE = 1;

/** A computed feature of the tree named `name` with `spec`. */
function featureRow(name: number, spec: Revived<FeatureSpec>) {
  return {
    name,
    spec,
    suppressed: false,
    hidden: false,
    consumedBy: null,
    status: { type: 'ok' as const },
    warnings: [],
  };
}

/**
 * The state of an app whose part has a Surface Sketch and a sketch in a plane, each shown with a curve and a region,
 * and `selection` selected; without the Surface Sketch where `surface` is false.
 */
function stateWithSketches(selection: readonly number[], surface = true): AppState {
  const initial = createApp({
    transport: new ScriptedTransport(() => ({ kind: 'transport', failure: 'unreachable' })),
    storage: null,
    library: memoryLibrary(() => 0),
    fonts: memoryFonts(),
    now: () => 0,
    specNames: SPEC_NAMES,
  }).store.getState();
  const empty = new Float32Array(0);
  const frame = { origin: [0, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] } as const;
  const shown = (feature: number, curve: number, region: number) => ({
    feature,
    pieces: [],
    frame,
    points: [],
    curves: [{ entity: curve, curve: 'circle' as const, polylines: [empty], middle: [0, 0, 0] as const }],
    regions: [{ name: region, positions: empty, triangles: new Uint32Array(0), inSketchProfile: false, laid: null }],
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
    appearance: { part: null, features: [], faces: [] },
  };
  return { ...initial, views: { ...initial.views, Main: main }, part, selection };
}

describe('the split line feature', () => {
  it('starts along the selected Surface Sketch, else awaits its sketch', () => {
    expect(newSplitLine(stateWithSketches([SURFACE_SKETCH]))).toEqual({ type: 'splitLine', sketch: SURFACE_SKETCH });
    expect(newSplitLine(stateWithSketches([PLANAR_SKETCH]))).toEqual({ type: 'splitLine', sketch: null });
    expect(newSplitLine(stateWithSketches([]))).toEqual({ type: 'splitLine', sketch: null });
  });

  it('is complete and previewable with its sketch, and shows what it splits in full', () => {
    const along = { type: 'splitLine' as const, sketch: SURFACE_SKETCH };
    expect(complete(along)).toBe(true);
    expect(complete({ ...along, sketch: null })).toBe(false);
    expect(FEATURES.splitLine.previewable({ ...along, sketch: null })).toBe(false);
    expect(FEATURES.splitLine.defaultPreview(along)).toBe('full');
  });

  it('takes a Surface Sketch from the tree, or by one of its curves or regions, and nothing else', () => {
    const state = stateWithSketches([]);
    expect(pickedSurfaceSketch({ kind: 'feature', name: SURFACE_SKETCH }, state)).toBe(SURFACE_SKETCH);
    expect(pickedSurfaceSketch({ kind: 'sketchCurve', name: SURFACE_CURVE }, state)).toBe(SURFACE_SKETCH);
    expect(pickedSurfaceSketch({ kind: 'region', name: SURFACE_REGION }, state)).toBe(SURFACE_SKETCH);
    // A sketch in a plane has no Faces to split.
    expect(pickedSurfaceSketch({ kind: 'feature', name: PLANAR_SKETCH }, state)).toBeNull();
    expect(pickedSurfaceSketch({ kind: 'sketchCurve', name: PLANAR_CURVE }, state)).toBeNull();
    expect(pickedSurfaceSketch({ kind: 'region', name: PLANAR_REGION }, state)).toBeNull();
    expect(pickedSurfaceSketch({ kind: 'face', name: FACE }, state)).toBeNull();
  });

  it('replaces its sketch with the one picked, and clears it when the same one is picked again', () => {
    const state = stateWithSketches([]);
    const awaiting = { type: 'splitLine' as const, sketch: null };
    const [field] = FEATURES.splitLine.fields(awaiting);
    const picked = field?.pick(awaiting, { kind: 'region', name: SURFACE_REGION }, state);
    expect(picked).toEqual({ type: 'splitLine', sketch: SURFACE_SKETCH });
    expect(picked && field?.pick(picked, { kind: 'feature', name: SURFACE_SKETCH }, state)).toEqual(awaiting);
    expect(field?.pick(awaiting, { kind: 'sketchCurve', name: PLANAR_CURVE }, state)).toBeNull();
    expect(SPEC_NAMES.names({ type: 'splitLine', sketch: SURFACE_SKETCH })).toEqual([SURFACE_SKETCH]);
    expect(SPEC_NAMES.renamed({ type: 'splitLine', sketch: SURFACE_SKETCH }, (name) => name + 100)).toEqual({
      type: 'splitLine',
      sketch: SURFACE_SKETCH + 100,
    });
  });

  it('is offered where the part has a Surface Sketch', () => {
    expect(hasSurfaceSketch(stateWithSketches([]))).toBe(true);
    expect(hasSurfaceSketch(stateWithSketches([], false))).toBe(false);
  });
});
