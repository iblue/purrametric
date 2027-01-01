import type { FeatureParameter } from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import { EXTRUDE_MEASURES } from './extrude-feature';
import type { SpecOf } from './feature-module';
import { CHAMFER_MEASURES } from './chamfer-feature';
import { FILLET_MEASURES } from './fillet-feature';
import { MOVE_FACE_MEASURES, NEUTRAL_MOTION } from './move-face-feature';
import { REVOLVE_MEASURES } from './revolve-feature';
import { SWEEP_MEASURES } from './sweep-feature';

const EXTENT: FeatureParameter = { type: 'extent' };
const FIRST: FeatureParameter = { type: 'first' };
const SECOND: FeatureParameter = { type: 'second' };
const TWIST: FeatureParameter = { type: 'twist' };

/** An extrusion of region 5 with `extent`. */
function extrusion(extent: SpecOf<'extrude'>['extent']): SpecOf<'extrude'> {
  return {
    type: 'extrude',
    profile: [5],
    extent,
    flip: false,
    start: { type: 'sketch' },
    draft: null,
    secondDraft: null,
    direction: null,
    result: { type: 'solid', operation: { type: 'newBody' } },
  };
}

/** A revolution of region 5 about line 6 with `extent`. */
function revolution(extent: SpecOf<'revolve'>['extent']): SpecOf<'revolve'> {
  return {
    type: 'revolve',
    profile: [5],
    axis: 6,
    extent,
    flip: false,
    result: { type: 'solid', operation: { type: 'newBody' } },
  };
}

describe('the lengths of an extrusion', () => {
  it('are the length of a blind end and the total of a symmetric extent', () => {
    const blind = extrusion({ type: 'oneSide', end: { type: 'blind', length: 10 } });
    expect(EXTRUDE_MEASURES.value(blind, EXTENT)).toBe(10);
    expect(EXTRUDE_MEASURES.withValue(blind, EXTENT, 12).extent).toEqual({
      type: 'oneSide',
      end: { type: 'blind', length: 12 },
    });
    const symmetric = extrusion({ type: 'symmetric', length: 8 });
    expect(EXTRUDE_MEASURES.value(symmetric, EXTENT)).toBe(8);
    expect(EXTRUDE_MEASURES.withValue(symmetric, EXTENT, 6).extent).toEqual({ type: 'symmetric', length: 6 });
  });

  it('are those of each blind side of two, and none of an end up to a vertex', () => {
    const two = extrusion({
      type: 'twoSides',
      first: { type: 'blind', length: 3 },
      second: { type: 'upToVertex', vertex: 9, offset: 0 },
    });
    expect(EXTRUDE_MEASURES.value(two, FIRST)).toBe(3);
    expect(EXTRUDE_MEASURES.value(two, SECOND)).toBeNull();
    expect(EXTRUDE_MEASURES.value(two, EXTENT)).toBeNull();
    expect(EXTRUDE_MEASURES.withValue(two, FIRST, 4).extent).toEqual({
      type: 'twoSides',
      first: { type: 'blind', length: 4 },
      second: { type: 'upToVertex', vertex: 9, offset: 0 },
    });
    const upTo = extrusion({ type: 'oneSide', end: { type: 'upToVertex', vertex: 9, offset: 0 } });
    expect(EXTRUDE_MEASURES.value(upTo, EXTENT)).toBeNull();
  });

  it('are none of an end through all, whose length the kernel derives', () => {
    const through = extrusion({ type: 'oneSide', end: { type: 'throughAll' } });
    expect(EXTRUDE_MEASURES.value(through, EXTENT)).toBeNull();
    const two = extrusion({ type: 'twoSides', first: { type: 'throughAll' }, second: { type: 'blind', length: 2 } });
    expect([FIRST, SECOND].map((p) => EXTRUDE_MEASURES.value(two, p))).toEqual([null, 2]);
  });
});

describe('the angles of a revolution', () => {
  it('are the angle of one side, the total of a symmetric extent, and each of two sides', () => {
    const one = revolution({ type: 'oneSide', angle: 1 });
    expect(REVOLVE_MEASURES.value(one, EXTENT)).toBe(1);
    expect(REVOLVE_MEASURES.withValue(one, EXTENT, 2).extent).toEqual({ type: 'oneSide', angle: 2 });
    const symmetric = revolution({ type: 'symmetric', angle: 3 });
    expect(REVOLVE_MEASURES.withValue(symmetric, EXTENT, 2).extent).toEqual({ type: 'symmetric', angle: 2 });
    const two = revolution({ type: 'twoSides', first: 1, second: 2 });
    expect([FIRST, SECOND, EXTENT].map((p) => REVOLVE_MEASURES.value(two, p))).toEqual([1, 2, null]);
    expect(REVOLVE_MEASURES.withValue(two, SECOND, 0.5).extent).toEqual({ type: 'twoSides', first: 1, second: 0.5 });
    expect(REVOLVE_MEASURES.value(one, FIRST)).toBeNull();
  });
});

describe('the twist of a sweep', () => {
  it('is an angle of any sign, the one number of a sweep', () => {
    const sweep: SpecOf<'sweep'> = {
      type: 'sweep',
      profile: [5],
      path: [6],
      twist: 1,
      result: { type: 'solid', operation: { type: 'newBody' } },
      direction: null,
      orientation: 'followsPath',
    };
    expect(SWEEP_MEASURES.unit(TWIST)).toBe('angle');
    expect(SWEEP_MEASURES.range(TWIST)).toBe('any');
    expect(SWEEP_MEASURES.value(sweep, TWIST)).toBe(1);
    expect(SWEEP_MEASURES.withValue(sweep, TWIST, -7).twist).toBe(-7);
    expect([EXTENT, FIRST, SECOND].map((p) => SWEEP_MEASURES.value(sweep, p))).toEqual([null, null, null]);
    expect(SWEEP_MEASURES.withValue(sweep, EXTENT, 2)).toBe(sweep);
  });

  it('stands apart from the numbers of other features, which take positive values only', () => {
    expect([EXTRUDE_MEASURES, REVOLVE_MEASURES, FILLET_MEASURES].map((m) => m.range(EXTENT))).toEqual([
      'positive',
      'positive',
      'positive',
    ]);
  });
});

/** The names of the numbers of a set of a chamfer. */
const first = (set: number) => ({ type: 'chamferFirst', set }) as const;
const second = (set: number) => ({ type: 'chamferSecond', set }) as const;
const angle = (set: number) => ({ type: 'chamferAngle', set }) as const;

/** The measure of a set of a chamfer. */
const measureOf = (spec: SpecOf<'chamfer'>, set: number) => spec.sets[set]?.measure;

describe('the numbers of a chamfer', () => {
  const chamfer: SpecOf<'chamfer'> = {
    type: 'chamfer',
    sets: [
      { targets: [1], measure: { type: 'equal', width: 1 } },
      { targets: [2], measure: { type: 'twoOffsets', first: 2, second: 3, flip: false } },
      { targets: [3], measure: { type: 'offsetAngle', width: 4, angle: 0.5, flip: true } },
    ],
    propagate: true,
    propagatesOver: 'bodyAsRounded',
    corner: 'face',
  };

  it('are lengths, and an acute angle', () => {
    expect(CHAMFER_MEASURES.unit(first(0))).toBe('length');
    expect(CHAMFER_MEASURES.unit(second(1))).toBe('length');
    expect(CHAMFER_MEASURES.unit(angle(2))).toBe('angle');
    expect(CHAMFER_MEASURES.range(first(0))).toBe('positive');
    expect(CHAMFER_MEASURES.range(angle(2))).toBe('acute');
  });

  it('read each number of its set, and no number a measure does not have', () => {
    expect(CHAMFER_MEASURES.value(chamfer, first(0))).toBe(1);
    expect(CHAMFER_MEASURES.value(chamfer, first(1))).toBe(2);
    expect(CHAMFER_MEASURES.value(chamfer, second(1))).toBe(3);
    expect(CHAMFER_MEASURES.value(chamfer, first(2))).toBe(4);
    expect(CHAMFER_MEASURES.value(chamfer, angle(2))).toBe(0.5);
    expect(CHAMFER_MEASURES.value(chamfer, second(0))).toBeNull();
    expect(CHAMFER_MEASURES.value(chamfer, angle(1))).toBeNull();
    expect(CHAMFER_MEASURES.value(chamfer, first(3))).toBeNull();
    expect(CHAMFER_MEASURES.value(chamfer, EXTENT)).toBeNull();
  });

  it('write each number and keep the others', () => {
    expect(measureOf(CHAMFER_MEASURES.withValue(chamfer, first(0), 9), 0)).toEqual({ type: 'equal', width: 9 });
    expect(measureOf(CHAMFER_MEASURES.withValue(chamfer, first(1), 9), 1)).toMatchObject({ first: 9, second: 3 });
    expect(measureOf(CHAMFER_MEASURES.withValue(chamfer, second(1), 9), 1)).toMatchObject({ first: 2, second: 9 });
    expect(measureOf(CHAMFER_MEASURES.withValue(chamfer, first(2), 9), 2)).toMatchObject({
      width: 9,
      angle: 0.5,
      flip: true,
    });
    expect(measureOf(CHAMFER_MEASURES.withValue(chamfer, angle(2), 1), 2)).toMatchObject({ width: 4, angle: 1 });
    expect(CHAMFER_MEASURES.withValue(chamfer, EXTENT, 9)).toBe(chamfer);
  });
});

describe('the distance of a move of faces', () => {
  it('is a length that is not negative, the one number shown as a mark, and the direction stays as it is', () => {
    const move: SpecOf<'moveFace'> = {
      type: 'moveFace',
      faces: [4],
      distance: 2,
      flip: true,
      motion: NEUTRAL_MOTION,
    };
    const distance: FeatureParameter = { type: 'distance' };
    expect(MOVE_FACE_MEASURES.unit(distance)).toBe('length');
    expect(MOVE_FACE_MEASURES.range(distance)).toBe('nonNegative');
    expect(MOVE_FACE_MEASURES.value(move, distance)).toBe(2);
    expect(MOVE_FACE_MEASURES.withValue(move, distance, 5)).toEqual({ ...move, distance: 5 });
    expect(MOVE_FACE_MEASURES.value(move, EXTENT)).toBeNull();
    expect(MOVE_FACE_MEASURES.withValue(move, EXTENT, 5)).toBe(move);
  });
});

describe('the sizes of a fillet', () => {
  it('are the size of each set, by its index, and the shape of a curvature-continuous section a share', () => {
    const fillet: SpecOf<'fillet'> = {
      type: 'fillet',
      sets: [
        { targets: [1], size: 1, controls: [] },
        { targets: [2], size: 2, controls: [] },
      ],
      sizeKind: 'radius',
      propagate: true,
      propagatesOver: 'bodyAsRounded',
      overflow: 'byConvexity',
      crossSection: { type: 'circular' },
      transition: 'straight',
    };
    expect(FILLET_MEASURES.value(fillet, { type: 'size', set: 1 })).toBe(2);
    expect(FILLET_MEASURES.value(fillet, { type: 'size', set: 2 })).toBeNull();
    expect(FILLET_MEASURES.value(fillet, EXTENT)).toBeNull();
    expect(FILLET_MEASURES.withValue(fillet, { type: 'size', set: 0 }, 5).sets).toEqual([
      { targets: [1], size: 5, controls: [] },
      { targets: [2], size: 2, controls: [] },
    ]);
    // The shape of a curvature-continuous section is a share of the turn, set by its slider and not in the view.
    const shape = { type: 'curvatureShape' } as const;
    const curvature: SpecOf<'fillet'> = { ...fillet, crossSection: { type: 'curvature', shape: 0.4, g3: true } };
    expect(FILLET_MEASURES.unit(shape)).toBe('percent');
    expect(FILLET_MEASURES.range(shape)).toBe('fraction');
    expect(FILLET_MEASURES.value(curvature, shape)).toBeNull();
  });
});
