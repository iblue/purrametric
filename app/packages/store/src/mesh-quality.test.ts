import { describe, expect, it } from 'vitest';

import {
  DRAG_MESH_ANGLE,
  DRAG_PIXELS,
  dragQuality,
  FINE_PIXELS,
  FINEST_CHORD,
  fineQuality,
  JUDGED_REFINEMENT,
  LADDER_FACTOR,
  ladderChord,
  MESH_ANGLE,
} from './mesh-quality';

describe('ladderChord', () => {
  it('keeps a step of the ladder and puts a chord between two steps on the lower one', () => {
    expect(ladderChord(0.125)).toBe(0.125);
    expect(ladderChord(1)).toBe(1);
    expect(ladderChord(8)).toBe(8);
    expect(ladderChord(0.2)).toBe(0.125);
    expect(ladderChord(0.249)).toBe(0.125);
    expect(ladderChord(3)).toBe(2);
  });

  it('keeps the step across a zoom by less than the factor of the ladder, and changes it beyond', () => {
    const chord = 0.13;
    const step = ladderChord(chord);
    expect(ladderChord(chord * 1.9)).toBe(step);
    expect(ladderChord(chord * LADDER_FACTOR)).toBe(step * LADDER_FACTOR);
  });

  it('is never coarser than the chord and less than a factor of the ladder finer, down to the finest chord', () => {
    for (let chord = 1e-3; chord < 1e3; chord *= 1.37) {
      const step = ladderChord(chord);
      expect(step).toBeLessThanOrEqual(Math.max(chord, FINEST_CHORD));
      expect(step * LADDER_FACTOR).toBeGreaterThan(chord);
    }
  });

  it('asks for no chord finer than the finest', () => {
    expect(ladderChord(FINEST_CHORD)).toBe(FINEST_CHORD);
    expect(ladderChord(FINEST_CHORD / 3)).toBe(FINEST_CHORD);
    expect(ladderChord(1e-9)).toBe(FINEST_CHORD);
  });

  it('refuses a chord that is not positive and finite', () => {
    expect(() => ladderChord(0)).toThrow('positive and finite');
    expect(() => ladderChord(-1)).toThrow('positive and finite');
    expect(() => ladderChord(Number.NaN)).toThrow('positive and finite');
    expect(() => ladderChord(Number.POSITIVE_INFINITY)).toThrow('positive and finite');
  });
});

describe('fineQuality and dragQuality', () => {
  it('put half a pixel and a few pixels on the ladder, with their angles', () => {
    const pixel = 0.3;
    expect(fineQuality(pixel)).toEqual({ chord: ladderChord(pixel * FINE_PIXELS), angle: MESH_ANGLE });
    expect(dragQuality(pixel)).toEqual({ chord: ladderChord(pixel * DRAG_PIXELS), angle: DRAG_MESH_ANGLE });
    expect(dragQuality(pixel).chord).toBeGreaterThan(fineQuality(pixel).chord);
  });

  it('are finer by the refinement while the surfaces are judged, at the same angles', () => {
    for (const quality of [fineQuality, dragQuality]) {
      expect(quality(0.3, true).chord).toBe(quality(0.3).chord / JUDGED_REFINEMENT);
      expect(quality(0.3, true).angle).toBe(quality(0.3).angle);
    }
  });
});
