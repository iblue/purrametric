// Tests of the split line page: how a new one starts, when it is complete, what its field takes from the tree and the
// 3D view, and its names.
import { describe, expect, it } from 'vitest';

import { FEATURES, SPEC_NAMES } from './registry';
import { complete, hasSurfaceSketch, newSplitLine, pickedSurfaceSketch } from './split-line-feature';
import {
  FACE,
  PLANAR_CURVE,
  PLANAR_REGION,
  PLANAR_SKETCH,
  stateWithSketches,
  SURFACE_CURVE,
  SURFACE_REGION,
  SURFACE_SKETCH,
} from './testing';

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
