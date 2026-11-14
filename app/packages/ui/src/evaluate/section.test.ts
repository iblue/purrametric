import type { BasePlaneView } from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import { sectionExtent, viewerSection } from './section';

/** The right plane, the y z plane of the world, and a plane whose normal points against the world's y. */
const PLANES: readonly BasePlaneView[] = [
  { plane: 'Right', frame: { origin: [0, 0, 0], x: [0, 1, 0], y: [0, 0, 1], z: [1, 0, 0] } },
  { plane: 'Top', frame: { origin: [0, 0, 0], x: [1, 0, 0], y: [0, 0, 1], z: [0, -1, 0] } },
];

describe('viewerSection', () => {
  it('cuts along the base plane normal at the offset, and the other side when reversed', () => {
    expect(viewerSection({ plane: 'Right', offset: 3, reversed: false }, PLANES)).toEqual({
      normal: [1, 0, 0],
      offset: 3,
    });
    const reversed = viewerSection({ plane: 'Right', offset: 3, reversed: true }, PLANES);
    expect(reversed?.normal[0]).toBe(-1);
    expect(reversed?.offset).toBe(-3);
  });

  it('cuts nothing along a plane the kernel has not reported', () => {
    expect(viewerSection({ plane: 'Front', offset: 0, reversed: false }, PLANES)).toBeNull();
  });
});

describe('sectionExtent', () => {
  const bounds = { min: [-1, 2, 0], max: [4, 6, 9] } as const;

  it('spans the box along the normal', () => {
    expect(sectionExtent(bounds, PLANES, 'Right')).toEqual({ min: -1, max: 4 });
  });

  it('takes the far end first along a normal against an axis', () => {
    expect(sectionExtent(bounds, PLANES, 'Top')).toEqual({ min: -6, max: -2 });
  });

  it('has none without a body or a plane', () => {
    expect(sectionExtent(null, PLANES, 'Right')).toBeNull();
    expect(sectionExtent(bounds, PLANES, 'Front')).toBeNull();
  });
});
