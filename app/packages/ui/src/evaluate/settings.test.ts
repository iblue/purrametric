import { describe, expect, it } from 'vitest';

import { DEFAULT_EVALUATE_SETTINGS, parseEvaluateSettings } from './settings';

describe('parseEvaluateSettings', () => {
  it('gives the defaults for nothing stored and for text that is no JSON', () => {
    expect(parseEvaluateSettings(null)).toEqual(DEFAULT_EVALUATE_SETTINGS);
    expect(parseEvaluateSettings('{not json')).toEqual(DEFAULT_EVALUATE_SETTINGS);
    expect(parseEvaluateSettings('[1, 2]')).toEqual(DEFAULT_EVALUATE_SETTINGS);
  });

  it('reads back what was stored', () => {
    const stored = {
      ...DEFAULT_EVALUATE_SETTINGS,
      display: { ...DEFAULT_EVALUATE_SETTINGS.display, rendering: 'basic' },
      zebra: { mode: 'isophote', stripes: 32, width: 0.3, turned: true, light: [1, 0, 0] },
      contours: {
        along: 'view',
        direction: [0, 1, 0],
        auto: false,
        distance: 0.25,
        offset: -3,
        strong: false,
        every: 10,
        width: 2,
        autoColor: false,
        color: 0xff8800,
        banded: true,
      },
      curvature: { ...DEFAULT_EVALUATE_SETTINGS.curvature, auto: false, fixed: { radius: { min: 1, max: 9 } } },
    };
    expect(parseEvaluateSettings(JSON.stringify(stored))).toEqual(stored);
  });

  it('shows the stripes in the world for a way to show them that is not known', () => {
    expect(parseEvaluateSettings(JSON.stringify({ zebra: { mode: 'reflection' } })).zebra.mode).toBe('world');
  });

  it('replaces every invalid field by its default and keeps the valid ones', () => {
    const settings = parseEvaluateSettings(
      JSON.stringify({
        display: { rendering: 'cheap', materials: false },
        zebra: { stripes: 1000, width: 1, light: [0, 0, 0], turned: true },
        contours: {
          along: 'up',
          direction: [0, 0, 0],
          distance: 0,
          offset: 'high',
          every: 1,
          width: 40,
          color: -1,
          banded: true,
        },
        draft: { angle: 2, pull: [0, 1] },
        comb: { density: 12.5, directions: 'w', lines: 3 },
        curvature: { quantity: 'volume', fixed: { mean: { min: 2, max: 1 }, gaussian: { min: -1, max: 1 } } },
        xray: { net: false, mesh: 'yes' },
        continuity: { required: 'G4', tolerances: { gap: -1, angle: 0.01 }, segments: 3 },
      }),
    );
    const d = DEFAULT_EVALUATE_SETTINGS;
    expect(settings.display).toEqual({ ...d.display, materials: false });
    expect(settings.zebra).toEqual({ ...d.zebra, turned: true });
    expect(settings.contours).toEqual({ ...d.contours, banded: true });
    expect(settings.draft).toEqual(d.draft);
    expect(settings.comb).toEqual({ ...d.comb, lines: 3 });
    expect(settings.curvature).toEqual({ ...d.curvature, fixed: { gaussian: { min: -1, max: 1 } } });
    expect(settings.xray).toEqual({ net: false, mesh: false });
    expect(settings.continuity).toEqual({ ...d.continuity, tolerances: { ...d.continuity.tolerances, angle: 0.01 } });
  });
});
