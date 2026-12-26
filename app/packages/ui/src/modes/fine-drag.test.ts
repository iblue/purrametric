// The pointer of a drag with fine steps: it follows the real one whole, a tenth of its way while fine, and never jumps.
import { describe, expect, it } from 'vitest';

import { FINE_SHARE, followFine } from './fine-drag';

describe('the pointer of a drag', () => {
  it('is the real pointer while no step is fine', () => {
    const pointer = followFine({ x: 3, y: 4 });
    expect(pointer.move({ x: 10.1, y: -7.3 }, false)).toEqual({ x: 10.1, y: -7.3 });
    expect(pointer.move({ x: 0.3, y: 0.1 }, false)).toEqual({ x: 0.3, y: 0.1 });
  });

  it('goes a tenth of the way of a fine step', () => {
    const pointer = followFine({ x: 100, y: 50 });
    const at = pointer.move({ x: 200, y: 0 }, true);
    expect(at.x).toBeCloseTo(100 + 100 * FINE_SHARE);
    expect(at.y).toBeCloseTo(50 - 50 * FINE_SHARE);
  });

  it('does not jump where the steps become fine or coarse again', () => {
    const pointer = followFine({ x: 0, y: 0 });
    pointer.move({ x: 100, y: 0 }, false);
    // The key alone, with the pointer at rest, moves nothing.
    expect(pointer.move({ x: 100, y: 0 }, true).x).toBeCloseTo(100);
    expect(pointer.move({ x: 150, y: 0 }, true).x).toBeCloseTo(105);
    expect(pointer.move({ x: 150, y: 0 }, false).x).toBeCloseTo(105);
    expect(pointer.move({ x: 160, y: 0 }, false).x).toBeCloseTo(115);
  });
});
