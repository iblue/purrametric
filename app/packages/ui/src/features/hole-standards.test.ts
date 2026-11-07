import { describe, expect, it } from 'vitest';

import {
  COUNTERSINK_ANGLE,
  DEFAULT_FIT,
  DEFAULT_SIZE,
  FIT_OPTIONS,
  hasFit,
  METRIC_SIZES,
  PRESET_OPTIONS,
  presetMeasures,
  presetOf,
  sizeOf,
  sizeOptions,
  sizesOf,
  type StandardHole,
} from './hole-standards';

/**
 * How far a tap drill of ISO 2306 lies from the major diameter less one pitch, in mm: drills come in steps of a tenth
 * (M12: 10.2 for 10.25).
 */
const TAP_DRILL_ROUNDING = 0.1;

/** The standard presets, without the custom one. */
const STANDARD_PRESETS = PRESET_OPTIONS.map((option) => option.value).filter((preset) => preset !== 'custom');

describe('the metric sizes', () => {
  it('rise, each with a tap drill of about one pitch below the major diameter', () => {
    const majors = METRIC_SIZES.map((size) => size.majorDiameter);
    expect(majors).toEqual(majors.toSorted((a, b) => a - b));
    for (const size of METRIC_SIZES) {
      expect(size.size).toBe(`M${size.majorDiameter}`);
      expect(Math.abs(size.tapDrill - (size.majorDiameter - size.pitch))).toBeLessThanOrEqual(TAP_DRILL_ROUNDING);
    }
  });

  it('have clearance holes above the major diameter, widening from fine to coarse, and heads wider still', () => {
    for (const size of METRIC_SIZES) {
      const { fine, medium, coarse } = size.clearance;
      expect([size.size, size.majorDiameter < fine, fine < medium, medium < coarse]).toEqual([
        size.size,
        true,
        true,
        true,
      ]);
    }
    const narrowHeads = METRIC_SIZES.filter(
      (size) =>
        (size.counterbore !== null && size.counterbore.diameter <= size.clearance.coarse) ||
        (size.countersink !== null && size.countersink <= size.clearance.coarse),
    );
    expect(narrowHeads).toEqual([]);
  });
});

describe('the sizes of a preset', () => {
  it('are those its standard gives: every size tapped or clearance, those of the tables headed', () => {
    expect(sizesOf('tapped')).toBe(METRIC_SIZES);
    expect(sizesOf('clearance')).toBe(METRIC_SIZES);
    expect(sizesOf('counterbore').map((size) => size.size)).toEqual([
      'M3',
      'M4',
      'M5',
      'M6',
      'M8',
      'M10',
      'M12',
      'M16',
      'M20',
      'M24',
    ]);
    expect(sizesOf('countersink').map((size) => size.size)).toEqual([
      'M3',
      'M4',
      'M5',
      'M6',
      'M8',
      'M10',
      'M12',
      'M16',
      'M20',
    ]);
    expect(sizeOptions('countersink')[0]).toEqual({ value: 'M3', code: 'M3' });
  });

  it('fall back to the default size where the preset does not give one', () => {
    expect(sizeOf('counterbore', 'M2').size).toBe(DEFAULT_SIZE);
    expect(sizeOf('tapped', 'M2').size).toBe('M2');
  });
});

describe('a standard hole', () => {
  it('is a tapped hole of the tap drill with the thread of its size, as a designation of ISO', () => {
    expect(presetMeasures({ preset: 'tapped', size: 'M8', fit: DEFAULT_FIT }, null)).toEqual({
      diameter: 6.8,
      head: { type: 'plain' },
      thread: {
        majorDiameter: 8,
        pitch: 1.25,
        extent: { type: 'full' },
        designation: { standard: 'Iso', size: 'M8', engagement: null },
      },
    });
  });

  it('keeps the extent of the thread it had', () => {
    const thread = presetMeasures({ preset: 'tapped', size: 'M5', fit: DEFAULT_FIT }, null).thread;
    expect(thread).not.toBeNull();
    if (thread === null) return;
    const deep = { ...thread, extent: { type: 'depth', depth: 7 } } as const;
    expect(presetMeasures({ preset: 'tapped', size: 'M6', fit: DEFAULT_FIT }, deep).thread?.extent).toEqual({
      type: 'depth',
      depth: 7,
    });
  });

  it('is a clearance hole of its series without a thread, with the counterbore or the countersink of its size', () => {
    expect(presetMeasures({ preset: 'clearance', size: 'M6', fit: 'coarse' }, null)).toEqual({
      diameter: 7,
      head: { type: 'plain' },
      thread: null,
    });
    expect(presetMeasures({ preset: 'counterbore', size: 'M6', fit: 'medium' }, null)).toEqual({
      diameter: 6.6,
      head: { type: 'counterbore', diameter: 11, depth: 6.4 },
      thread: null,
    });
    expect(presetMeasures({ preset: 'countersink', size: 'M6', fit: 'medium' }, null)).toEqual({
      diameter: 6.6,
      head: { type: 'countersink', diameter: 13.7, angle: COUNTERSINK_ANGLE },
      thread: null,
    });
  });

  it('is found again from its measures, for every preset, size and series', () => {
    for (const preset of STANDARD_PRESETS) {
      const fits = hasFit(preset) ? FIT_OPTIONS.map((option) => option.value) : [DEFAULT_FIT];
      for (const { size } of sizesOf(preset)) {
        for (const fit of fits) {
          const standard: StandardHole = { preset, size, fit };
          expect(presetOf(presetMeasures(standard, null))).toEqual(standard);
        }
      }
    }
  });

  it('is none once a measure is changed by hand or its thread is no standard one', () => {
    const tapped = presetMeasures({ preset: 'tapped', size: 'M6', fit: DEFAULT_FIT }, null);
    expect(presetOf({ ...tapped, diameter: 5.1 })).toBeNull();
    expect(tapped.thread).not.toBeNull();
    if (tapped.thread === null) return;
    expect(presetOf({ ...tapped, thread: { ...tapped.thread, designation: null } })).toBeNull();
    const counterbore = presetMeasures({ preset: 'counterbore', size: 'M8', fit: 'medium' }, null);
    expect(presetOf({ ...counterbore, head: { type: 'counterbore', diameter: 15, depth: 9 } })).toBeNull();
    expect(presetOf({ diameter: 5, head: { type: 'plain' }, thread: null })).toBeNull();
  });
});
