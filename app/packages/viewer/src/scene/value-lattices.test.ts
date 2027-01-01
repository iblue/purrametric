import { describe, expect, it } from 'vitest';

import type { FaceValues } from '../api';
import { cube, composedView } from '../testing/fixtures';
import { LATTICE_RECORD, latticeNodes, latticeValue, layOutLattices } from './value-lattices';
import { assembleViewGeometry } from './view-geometry';
import { ViewState } from './view-state';

/** More nodes than any test lays out. */
const ROOM = 10_000;

/** The values of a face whose triangles have the levels `levels`, `of` its numbers at the weights of corners 1 and 2. */
function faceValues(levels: number[], of: (x: number, y: number) => number[]): FaceValues {
  const values = levels.flatMap((level) => {
    const steps = 2 * level;
    const nodes: number[] = [];
    for (let b = 0; b <= steps; b++) {
      for (let a = 0; a <= steps - b; a++) {
        nodes.push(...of(steps === 0 ? 0 : a / steps, steps === 0 ? 0 : b / steps));
      }
    }
    return nodes;
  });
  return { levels: Uint8Array.from(levels), values: Float32Array.from(values) };
}

/** A quadratic of the weights of corners 1 and 2, with every coefficient. */
function quadratic(x: number, y: number): number {
  return 0.3 - x + 2 * y + 1.5 * x * x - 0.7 * x * y + 0.4 * y * y;
}

describe('layOutLattices', () => {
  const { body, faces } = cube([0, 0, 0], [1, 1, 1]);
  const view = new ViewState();
  view.set(composedView({ bodies: [body], faces }));
  const geometry = assembleViewGeometry(view);

  it('gives each triangle its level and the place of its nodes, in the order of the corner records', () => {
    // Faces 10 and 12 of two triangles each have values, face 11 between them has none.
    const values = new Map([
      [10, faceValues([1, 0], () => [1, 2])],
      [12, faceValues([2, 1], () => [3, 4])],
    ]);
    const layout = layOutLattices(geometry, values, 2, ROOM);
    expect(layout.triangleCount).toBe(geometry.cornerCount / 3);
    expect(layout.triangles).toHaveLength(layout.triangleCount * LATTICE_RECORD);
    expect(layout.nodeCount).toBe(6 + 1 + 15 + 6);
    expect(Array.from(layout.triangles.slice(0, 6 * LATTICE_RECORD))).toEqual([1, 1, 7, 0, 0, 0, 0, 0, 8, 2, 23, 1]);
    expect(Array.from(layout.nodes.slice(0, 2))).toEqual([1, 2]);
    expect(Array.from(layout.nodes.slice(7 * 2, 7 * 2 + 2))).toEqual([3, 4]);
  });

  it('leaves out a face whose values do not match its mesh', () => {
    const matching = faceValues([1, 1], () => [0, 0, 1]);
    const wrong: FaceValues[] = [
      faceValues([1], () => [0, 0, 1]),
      { ...matching, values: matching.values.subarray(3) },
      faceValues([1, 1], () => [0, 1]),
    ];
    for (const own of wrong) {
      const layout = layOutLattices(geometry, new Map([[10, own]]), 3, ROOM);
      expect(layout.nodeCount).toBe(0);
      expect(layout.triangles.every((n) => n === 0)).toBe(true);
    }
    expect(layOutLattices(geometry, new Map([[10, matching]]), 3, ROOM).nodeCount).toBe(12);
  });

  it('leaves out a face that does not fit, and takes a smaller one after it', () => {
    const values = new Map([
      [10, faceValues([2, 2], () => [1, 1])],
      [11, faceValues([1, 1], () => [2, 2])],
    ]);
    const layout = layOutLattices(geometry, values, 2, 20);
    expect(layout.nodeCount).toBe(12);
    expect(Array.from(layout.triangles.slice(0, 4 * LATTICE_RECORD))).toEqual([0, 0, 0, 0, 1, 1, 7, 1]);
  });
});

describe('latticeValue', () => {
  const geometry = { faces: [{ name: 10, triangles: [0, 1, 2] }], cornerCount: 3 };

  it.each([1, 2, 4, 8, 16])('gives back a quadratic everywhere at level %i', (level) => {
    const own = faceValues([level], (x, y) => [quadratic(x, y), x]);
    const layout = layOutLattices(geometry, new Map([[10, own]]), 2, ROOM);
    expect(layout.nodeCount).toBe(latticeNodes(level));
    const steps = 23;
    for (let i = 0; i <= steps; i++) {
      for (let j = 0; j <= steps - i; j++) {
        const [x, y] = [i / steps, j / steps];
        const [value, first] = latticeValue(layout, 0, [1 - x - y, x, y]);
        expect(value).toBeCloseTo(quadratic(x, y), 5);
        expect(first).toBeCloseTo(x, 5);
      }
    }
  });

  it('gives a triangle of level 0 its one value everywhere', () => {
    const layout = layOutLattices(geometry, new Map([[10, faceValues([0], () => [5, 6])]]), 2, ROOM);
    expect(latticeValue(layout, 0, [0.2, 0.3, 0.5])).toEqual([5, 6]);
  });
});
