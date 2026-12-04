import type { Revived, SurfaceSketchView } from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import type { Unwrapped } from '../../ui-store';
import { LAID_SQUARE } from './sketch.fixture';
import { flatChangesSomething, largestChange, strainAnalysis } from './strain-tint';

const CAMERA = { orientation: [0, 0, 0, 1], target: [0, 0, 0], height: 10 } as const;

/** The flat of a Surface Sketch whose lengths change by up to 2.4 % and angles by up to 0.0227 radians. */
const STRAINED: Revived<SurfaceSketchView> = {
  laid: null,
  turns: [],
  cut: null,
  faceCount: 1,
  largestStrain: 0.024,
  largestAngleChange: 0.0227,
  goesAround: false,
};

/** The flat of a Surface Sketch whose Faces are all unrolled: every length and angle true. */
const UNROLLED: Revived<SurfaceSketchView> = { ...STRAINED, largestStrain: null, largestAngleChange: null };

/** The Faces at rest in the flat, with the strain tint `strain`. */
function atRest(strain: Unwrapped['strain']): Unwrapped {
  return { camera: CAMERA, shown: { kind: 'flat', shadows: 1, fading: null }, strain };
}

describe('largestChange', () => {
  it('is the largest change of the quantity the flat makes', () => {
    expect(largestChange(STRAINED, 'length')).toBe(0.024);
    expect(largestChange(STRAINED, 'angle')).toBe(0.0227);
  });

  it('is none where the flat does not change the quantity, so that there is nothing to scale to', () => {
    expect(largestChange(UNROLLED, 'length')).toBeNull();
    expect(largestChange(UNROLLED, 'angle')).toBeNull();
    expect(largestChange({ ...STRAINED, largestAngleChange: 0 }, 'angle')).toBeNull();
  });
});

describe('flatChangesSomething', () => {
  it('holds for a flat that strains lengths, not for one whose Faces are all unrolled or for no Surface Sketch', () => {
    expect(flatChangesSomething(STRAINED)).toBe(true);
    expect(flatChangesSomething(UNROLLED)).toBe(false);
    expect(flatChangesSomething(null)).toBe(false);
    expect(flatChangesSomething(undefined)).toBe(false);
  });
});

describe('strainAnalysis', () => {
  it('colours the laid Faces by the changes the kernel gave, scaled to the largest of the quantity chosen', () => {
    const length = strainAnalysis(atRest('length'), STRAINED, LAID_SQUARE);
    expect(length).toEqual({
      kind: 'strain',
      quantity: 'length',
      largest: 0.024,
      values: new Map([[1, LAID_SQUARE.faces[0]?.changes]]),
    });
    expect(strainAnalysis(atRest('angle'), STRAINED, LAID_SQUARE)).toMatchObject({
      quantity: 'angle',
      largest: 0.0227,
    });
  });

  it('shares the arrays of the changes with the laid Faces, so that the viewer uploads them once', () => {
    const tint = strainAnalysis(atRest('length'), STRAINED, LAID_SQUARE);
    expect(tint?.values.get(1)).toBe(LAID_SQUARE.faces[0]?.changes);
  });

  it('is none while the tint is off', () => {
    expect(strainAnalysis(atRest(null), STRAINED, LAID_SQUARE)).toBeNull();
    expect(strainAnalysis(null, STRAINED, LAID_SQUARE)).toBeNull();
  });

  it('is none while the Faces are not at rest in the flat', () => {
    const moving: Unwrapped = {
      camera: CAMERA,
      shown: { kind: 'moving', toward: 'flat', stage: null },
      strain: 'length',
    };
    expect(strainAnalysis(moving, STRAINED, LAID_SQUARE)).toBeNull();
  });

  it('is none where the flat changes nothing of the quantity, or there are no laid Faces', () => {
    expect(strainAnalysis(atRest('length'), UNROLLED, LAID_SQUARE)).toBeNull();
    expect(strainAnalysis(atRest('angle'), { ...STRAINED, largestAngleChange: 0 }, LAID_SQUARE)).toBeNull();
    expect(strainAnalysis(atRest('length'), null, LAID_SQUARE)).toBeNull();
    expect(strainAnalysis(atRest('length'), STRAINED, null)).toBeNull();
  });
});
