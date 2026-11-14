import { describe, expect, it } from 'vitest';

import { cube, composedView } from '../testing/fixtures';
import { CORNER_VALUES, expandCornerValues, POINT_VALUES } from './corner-values';
import { assembleViewGeometry } from './view-geometry';
import { ViewState } from './view-state';

describe('expandCornerValues', () => {
  const { body, faces } = cube([0, 0, 0], [1, 1, 1]);
  const view = new ViewState();
  view.set(composedView({ bodies: [body], faces }));
  const geometry = assembleViewGeometry(view);

  it('gives each corner the values of its point, and marks the faces that have values', () => {
    // Face 10: four points with the values (i, 10 i).
    const values = new Map([[10, Float32Array.from([0, 0, 1, 10, 2, 20, 3, 30])]]);
    const out = expandCornerValues(geometry, values);
    expect(out).toHaveLength(geometry.cornerCount * CORNER_VALUES);
    // The quad's triangles are (0, 1, 2) and (0, 2, 3).
    expect(Array.from(out.slice(0, 6 * CORNER_VALUES))).toEqual([
      0, 0, 1, 1, 10, 1, 2, 20, 1, 0, 0, 1, 2, 20, 1, 3, 30, 1,
    ]);
    // Face 11 has none.
    expect(Array.from(out.slice(6 * CORNER_VALUES, 12 * CORNER_VALUES)).every((v) => v === 0)).toBe(true);
  });

  it('shows a face whose values do not match its mesh without values', () => {
    const out = expandCornerValues(geometry, new Map([[10, new Float32Array(3 * POINT_VALUES)]]));
    expect(Array.from(out).every((v) => v === 0)).toBe(true);
  });
});
