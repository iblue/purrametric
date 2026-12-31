// The section through the elements of a running optimization: one area per size, separately for material and void.
import { describe, expect, it } from 'vitest';

import { elementAreas } from './elements';

const tile = {
  positions: new Float32Array([0, 0, 0, 1, 0, 0, 1, 1, 0]),
  normals: new Float32Array([0, 0, 1, 0, 0, 1, 0, 0, 1]),
  triangles: new Uint32Array([0, 1, 2]),
};
const none = { positions: new Float32Array(), normals: new Float32Array(), triangles: new Uint32Array() };

describe('the elements in a section', () => {
  it('are drawn in one colour per size, with void paler than material', () => {
    const areas = elementAreas([
      { size: 4, count: 3, solid: tile, void: tile },
      { size: 2, count: 8, solid: tile, void: none },
    ]);
    expect(areas).toHaveLength(3);
    const [coarse, empty, fine] = areas;
    expect(coarse?.color.slice(0, 3)).toEqual(empty?.color.slice(0, 3));
    expect(coarse?.color.slice(0, 3)).not.toEqual(fine?.color.slice(0, 3));
    expect(empty?.color[3]).toBeLessThan(coarse?.color[3] ?? 0);
  });

  it('give the finest size the same colour however many sizes there are', () => {
    const size = { size: 1, count: 1, solid: tile, void: none };
    const last = (n: number) => elementAreas(Array.from({ length: n }, () => size)).at(-1)?.color;
    expect(last(2)).toEqual(last(5));
  });

  it('draw nothing without a section', () => {
    expect(elementAreas([{ size: 1, count: 1, solid: none, void: none }])).toEqual([]);
  });
});
