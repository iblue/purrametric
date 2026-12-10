import { describe, expect, it } from 'vitest';

import type { MarkArea, MarkStyle } from '../api';
import { CORNER_STRIDE } from './face-corners';
import { assembleMarks } from './marks';
import { SEGMENT_VERTICES, SLOT_VERTEX_SLOT, SLOT_VERTEX_STRIDE } from './view-geometry';

const BLUE: MarkStyle = { color: [0, 0, 1, 1], width: 1 };
const RED: MarkStyle = { color: [1, 0, 0, 1], width: 2, dash: [4, 2], behind: 'faint' };

/** A triangle in the plane z = `z`, its normals up, as an area of the marks. */
function triangle(z: number, color: MarkArea['color'], behind?: MarkArea['behind']): MarkArea {
  return {
    positions: [0, 0, z, 1, 0, z, 0, 1, z],
    normals: [0, 0, 1, 0, 0, 1, 0, 0, 1],
    triangles: [0, 1, 2],
    color,
    ...(behind === undefined ? {} : { behind }),
  };
}

describe('assembleMarks', () => {
  it('groups lines and points by style, the points as segments without length', () => {
    const geometry = assembleMarks({
      lines: [
        {
          points: [
            [0, 0, 0],
            [1, 0, 0],
            [1, 1, 0],
          ],
          style: BLUE,
        },
        {
          points: [
            [0, 0, 5],
            [0, 0, 6],
          ],
          style: { ...RED },
        },
        { points: [[9, 9, 9]], style: BLUE },
      ],
      points: [{ point: [2, 3, 4], style: { color: [0, 0, 1, 1], width: 1 } }],
    });
    expect(geometry.layers).toHaveLength(2);
    const [blue, red] = geometry.layers;
    expect(blue?.style).toBe(BLUE);
    // Two segments of the first line, none of the line of one point, one of the point.
    expect(blue?.segmentCount).toBe(3);
    const dot = Array.from(blue?.segments.slice(2 * SEGMENT_VERTICES * SLOT_VERTEX_STRIDE) ?? []);
    expect(dot).toEqual([2, 3, 4, 0, 2, 3, 4, 0]);
    expect(red?.segmentCount).toBe(1);
    expect(red?.segments[SLOT_VERTEX_SLOT]).toBe(0);
    expect(geometry.bounds).toEqual({ min: [0, 0, 0], max: [9, 9, 9] });
  });

  it('has no layers and no box without marks', () => {
    const geometry = assembleMarks({ lines: [], points: [] });
    expect(geometry.layers).toEqual([]);
    expect(geometry.areas).toEqual([]);
    expect(geometry.bounds).toBeNull();
  });

  it('groups areas by colour and what faces in front do, each triangle as three corner records', () => {
    const geometry = assembleMarks({
      lines: [],
      points: [],
      areas: [
        triangle(0, [1, 0, 0, 0.5], 'faint'),
        triangle(1, [0, 0, 1, 0.5]),
        triangle(2, [1, 0, 0, 0.5], 'faint'),
        triangle(3, [1, 0, 0, 0.5], 'hidden'),
      ],
    });
    // Hidden behind faces when not said otherwise: the second and the fourth area differ in colour only.
    expect(geometry.areas.map((area) => [area.color, area.behind, area.cornerCount])).toEqual([
      [[1, 0, 0, 0.5], 'faint', 6],
      [[0, 0, 1, 0.5], 'hidden', 3],
      [[1, 0, 0, 0.5], 'hidden', 3],
    ]);
    expect(geometry.areas[0]?.corners.length).toBe(6 * CORNER_STRIDE);
    expect(geometry.bounds).toEqual({ min: [0, 0, 0], max: [1, 1, 3] });
  });

  it('refuses an area whose triangles name points it does not have', () => {
    const area: MarkArea = {
      positions: [0, 0, 0, 1, 0, 0, 0, 1, 0],
      normals: [0, 0, 1, 0, 0, 1, 0, 0, 1],
      triangles: [0, 1, 3],
      color: [1, 0, 0, 1],
    };
    expect(() => assembleMarks({ lines: [], points: [], areas: [area] })).toThrow(
      'area 0: triangle 0 beyond its 3 points',
    );
  });
});
