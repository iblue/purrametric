import { describe, expect, it } from 'vitest';

import { constrainedNames, entityPoints, outsideKind, type ViewConstraint } from './sketch-model';

describe('constrainedNames', () => {
  it('lists the objects of a relation in the order of its fields', () => {
    expect(constrainedNames({ type: 'horizontalLine', line: 3 })).toEqual([3]);
    expect(constrainedNames({ type: 'symmetric', a: 1, b: 2, line: 3 })).toEqual([1, 2, 3]);
    expect(constrainedNames({ type: 'tangent', curveA: 4, curveB: 5 })).toEqual([4, 5]);
    expect(constrainedNames({ type: 'pointOnCurve', point: 6, curve: 7 })).toEqual([6, 7]);
  });

  it('never takes the value of a dimension for a name', () => {
    expect(constrainedNames({ type: 'pointPointDistance', a: 1, b: 2, value: 10 })).toEqual([1, 2]);
    expect(constrainedNames({ type: 'radius', circle: 6, value: 3 })).toEqual([6]);
    expect(constrainedNames({ type: 'angle', lineA: 1, lineB: 2, value: 1, supplementary: false })).toEqual([1, 2]);
  });

  it('lists every numeric field of a relation, which carries no value (the general case)', () => {
    const relations: ViewConstraint[] = [
      { type: 'verticalPoints', a: 1, b: 2 },
      { type: 'parallel', lineA: 1, lineB: 2 },
      { type: 'collinear', lineA: 1, lineB: 2 },
      { type: 'midpoint', point: 1, line: 2 },
      { type: 'concentric', a: 1, b: 2 },
      { type: 'fix', point: 1 },
    ];
    for (const relation of relations) {
      const numeric = Object.values(relation).filter((value) => typeof value === 'number');
      expect(constrainedNames(relation)).toEqual(numeric);
    }
  });
});

describe('entityPoints', () => {
  it('lists the points of an entity in the order of its geometry', () => {
    expect(entityPoints({ type: 'point', point: 1 })).toEqual([1]);
    expect(entityPoints({ type: 'line', start: 1, end: 2 })).toEqual([1, 2]);
    expect(entityPoints({ type: 'circle', center: 1, radius: 3 })).toEqual([1]);
    expect(entityPoints({ type: 'arc', center: 1, start: 2, mid: 3, end: 4 })).toEqual([1, 2, 3, 4]);
    expect(entityPoints({ type: 'ellipse', center: 1, major: 2, minor: 3 })).toEqual([1, 2, 3]);
    expect(entityPoints({ type: 'ellipticalArc', center: 1, major: 2, minor: 3, start: 4, mid: 5, end: 6 })).toEqual([
      1, 2, 3, 4, 5, 6,
    ]);
  });
});

describe('outsideKind', () => {
  const BODIES = new Set([1]);

  it('takes a vertex as a point and a face as nothing', () => {
    expect(outsideKind({ kind: 'vertex', bodies: BODIES })).toBe('point');
    expect(outsideKind({ kind: 'face', bodies: BODIES })).toBeNull();
  });

  it('takes an edge or a curve of an earlier sketch by its curve', () => {
    expect(outsideKind({ kind: 'edge', curve: 'line', bodies: BODIES })).toBe('line');
    expect(outsideKind({ kind: 'edge', curve: 'circle', bodies: BODIES })).toBe('round');
    expect(outsideKind({ kind: 'sketchCurve', curve: 'ellipse' })).toBe('ellipse');
  });

  it('takes curves the sketch has no entity for, and curves of no known kind, as nothing', () => {
    expect(outsideKind({ kind: 'edge', curve: 'nurbs', bodies: BODIES })).toBeNull();
    expect(outsideKind({ kind: 'edge', curve: 'intersection', bodies: BODIES })).toBeNull();
    expect(outsideKind({ kind: 'edge', curve: 'onSurface', bodies: BODIES })).toBeNull();
    expect(outsideKind({ kind: 'sketchCurve', curve: null })).toBeNull();
  });
});
