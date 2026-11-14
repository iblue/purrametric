import { describe, expect, it } from 'vitest';

import type { MarkStyle } from '../api';
import { assembleMarks } from './marks';
import { SEGMENT_VERTICES, SLOT_VERTEX_SLOT, SLOT_VERTEX_STRIDE } from './view-geometry';

const BLUE: MarkStyle = { color: [0, 0, 1, 1], width: 1 };
const RED: MarkStyle = { color: [1, 0, 0, 1], width: 2, dash: [4, 2], behind: 'faint' };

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
    expect(geometry.bounds).toBeNull();
  });
});
