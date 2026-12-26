// Tests of the split line page: how a new one starts, when it is complete, what its field takes from the tree and the
// 3D view, and its names.
import { describe, expect, it } from 'vitest';

import { FEATURES, SPEC_NAMES } from './registry';
import { complete, hasSplitSketch, newSplitLine, pickedSplitSketch } from './split-line-feature';
import {
  FACE,
  featureRow,
  PLANAR_CURVE,
  PLANAR_REGION,
  PLANAR_SKETCH,
  stateWithSketches,
  SURFACE_CURVE,
  SURFACE_REGION,
  SURFACE_SKETCH,
} from './testing';
import { newTransformSketch } from './transform-sketch-feature';

describe('the split line feature', () => {
  it('starts along the selected sketch, on Faces or in a plane, else awaits its sketch', () => {
    expect(newSplitLine(stateWithSketches([SURFACE_SKETCH]))).toEqual({ type: 'splitLine', sketch: SURFACE_SKETCH });
    expect(newSplitLine(stateWithSketches([PLANAR_SKETCH]))).toEqual({ type: 'splitLine', sketch: PLANAR_SKETCH });
    expect(newSplitLine(stateWithSketches([]))).toEqual({ type: 'splitLine', sketch: null });
  });

  it('is complete and previewable with its sketch, and shows what it splits in full', () => {
    const along = { type: 'splitLine' as const, sketch: SURFACE_SKETCH };
    expect(complete(along)).toBe(true);
    expect(complete({ ...along, sketch: null })).toBe(false);
    expect(FEATURES.splitLine.previewable({ ...along, sketch: null })).toBe(false);
    expect(FEATURES.splitLine.defaultPreview(along)).toBe('full');
  });

  it('takes a sketch on Faces or in a plane from the tree, or by one of its curves or regions, and nothing else', () => {
    const state = stateWithSketches([]);
    expect(pickedSplitSketch({ kind: 'feature', name: SURFACE_SKETCH }, state)).toBe(SURFACE_SKETCH);
    expect(pickedSplitSketch({ kind: 'sketchCurve', name: SURFACE_CURVE }, state)).toBe(SURFACE_SKETCH);
    expect(pickedSplitSketch({ kind: 'region', name: SURFACE_REGION }, state)).toBe(SURFACE_SKETCH);
    expect(pickedSplitSketch({ kind: 'feature', name: PLANAR_SKETCH }, state)).toBe(PLANAR_SKETCH);
    expect(pickedSplitSketch({ kind: 'sketchCurve', name: PLANAR_CURVE }, state)).toBe(PLANAR_SKETCH);
    expect(pickedSplitSketch({ kind: 'region', name: PLANAR_REGION }, state)).toBe(PLANAR_SKETCH);
    expect(pickedSplitSketch({ kind: 'face', name: FACE }, state)).toBeNull();
  });

  it('replaces its sketch with the one picked, and clears it when the same one is picked again', () => {
    const state = stateWithSketches([]);
    const awaiting = { type: 'splitLine' as const, sketch: null };
    const [field] = FEATURES.splitLine.fields(awaiting);
    const picked = field?.pick(awaiting, { kind: 'region', name: SURFACE_REGION }, state);
    expect(picked).toEqual({ type: 'splitLine', sketch: SURFACE_SKETCH });
    expect(picked && field?.pick(picked, { kind: 'feature', name: SURFACE_SKETCH }, state)).toEqual(awaiting);
    expect(picked && field?.pick(picked, { kind: 'sketchCurve', name: PLANAR_CURVE }, state)).toEqual({
      type: 'splitLine',
      sketch: PLANAR_SKETCH,
    });
    expect(field?.pick(awaiting, { kind: 'face', name: FACE }, state)).toBeNull();
    expect(SPEC_NAMES.names({ type: 'splitLine', sketch: SURFACE_SKETCH })).toEqual([SURFACE_SKETCH]);
    expect(SPEC_NAMES.renamed({ type: 'splitLine', sketch: SURFACE_SKETCH }, (name) => name + 100)).toEqual({
      type: 'splitLine',
      sketch: SURFACE_SKETCH + 100,
    });
  });

  it('takes a copy and a linked copy, on Faces or in a plane, no Transform Sketch that moves one and none in space', () => {
    const state = stateWithSketches([]);
    const { part } = state;
    if (part === null) throw new Error('the state has a part');
    const copy = newTransformSketch(state, SURFACE_SKETCH);
    const flat = { type: 'plane', placement: { type: 'base', plane: 'Top' }, flip: false } as const;
    const [COPY, LINK, FLAT, MOVE, SPACE, SPACE_COPY] = [60, 61, 62, 63, 64, 65];
    const features = [
      ...part.features,
      featureRow(COPY, copy),
      featureRow(LINK, { ...copy, result: 'link' }),
      featureRow(FLAT, { ...copy, placement: flat }),
      featureRow(MOVE, { ...copy, result: 'move' }),
      featureRow(SPACE, { type: 'spatialSketch' }),
      featureRow(SPACE_COPY, { ...copy, source: SPACE, placement: { type: 'source' } }),
    ];
    const pick = (name: number) =>
      pickedSplitSketch({ kind: 'feature', name }, { ...state, part: { ...part, features } });
    expect([COPY, LINK, FLAT, MOVE, SPACE, SPACE_COPY].map(pick)).toEqual([COPY, LINK, FLAT, null, null, null]);
    expect(newSplitLine({ ...state, part: { ...part, features }, selection: [COPY] }).sketch).toBe(COPY);
  });

  it('is offered where the part has a sketch on Faces or in a plane', () => {
    const state = stateWithSketches([]);
    const { part } = state;
    if (part === null) throw new Error('the state has a part');
    const offered = (features: typeof part.features) => hasSplitSketch({ ...state, part: { ...part, features } });
    expect(hasSplitSketch(state)).toBe(true);
    expect(hasSplitSketch(stateWithSketches([], false))).toBe(true);
    expect(offered([featureRow(60, { type: 'spatialSketch' })])).toBe(false);
    expect(offered([])).toBe(false);
  });
});
