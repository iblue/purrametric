import { describe, expect, it } from 'vitest';

import type { Look } from '../api';
import { ViewerBug } from '../bug';
import { near } from '../testing/matchers';
import {
  DEFAULT_SHEET_LOOK,
  DEFAULT_SOLID_LOOK,
  featureKey,
  isLookId,
  LOOK_FLOATS,
  LOOK_GROUPS,
  LOOK_IDS,
  lookColor,
  lookKey,
  lookProperties,
  LookTable,
  MIN_LAYER_HEIGHT,
  MIN_TOOL_DIAMETER,
  packLook,
  PATTERN_NUMBERS,
  resolveLook,
  SCALE_RANGE,
  SHEET_LOOK_ROW,
  SOLID_LOOK_ROW,
  switchLook,
} from './looks';
import { linearColor, linearToSrgb, normalReflectance, packRgb, rgb, srgbColor } from './materials';

describe('the library of looks', () => {
  it('holds every look of the six groups and none of the effects', () => {
    expect(LOOK_IDS).toHaveLength(41);
    expect(new Set(LOOK_IDS.map((id) => lookProperties(id).group))).toEqual(new Set(LOOK_GROUPS));
    for (const effect of ['rust', 'patina', 'iridescent', 'hologram', 'lava']) {
      expect(isLookId(effect)).toBe(false);
    }
    expect(isLookId('aluBrushed')).toBe(true);
    expect(isLookId('toString')).toBe(false);
  });

  it('says what each look lets the user set', () => {
    const pla = lookProperties('pla');
    expect(pla.group).toBe('print');
    expect(pla.tints).not.toBeNull();
    expect(pla.layer).toBe(0.2);
    expect(pla.axis).toBeNull();
    const milled = lookProperties('aluMilled');
    expect(milled.axis).toEqual({ kind: 'tool', default: 'y' });
    expect(milled.toolDiameter).toBe(20);
    expect(milled.tints).toBeNull();
    expect(lookProperties('carpaint').scale).toEqual({ size: 0.03, label: 'flakeSize' });
    expect(lookProperties('wood').scale).toEqual({ size: 2.4, label: 'textureSize' });
    expect(lookProperties('chrome').scale).toBeNull();
  });

  it('shows the chosen colour of a look that takes one, else the library colour', () => {
    expect(lookColor({ material: 'pla', color: 0x123456 })).toBe(0x123456);
    expect(lookColor({ material: 'pla' })).toBe(lookProperties('pla').color);
    expect(lookColor({ material: 'chrome', color: 0x123456 })).toBe(lookProperties('chrome').color);
    expect(lookColor({ material: 'unknown', color: 0x123456 })).toBe(0x123456);
  });

  it('keeps the settings two looks share when the material changes, and drops the others', () => {
    const printed: Look = { material: 'pla', color: 0x00ff00, layer: 0.1, buildDirection: '-z', roughness: 0.9 };
    expect(switchLook(printed, 'abs')).toEqual({ material: 'abs', color: 0x00ff00, layer: 0.1, buildDirection: '-z' });
    // Another group: the colour does not carry over, nor the print's settings.
    expect(switchLook(printed, 'plasticGlossy')).toEqual({ material: 'plasticGlossy' });
    expect(switchLook({ material: 'aluMilled', axis: 'z', toolDiameter: 8 }, 'steelMilled')).toEqual({
      material: 'steelMilled',
      axis: 'z',
      toolDiameter: 8,
    });
    // The axis of a turned look means another thing than that of a milled one.
    expect(switchLook({ material: 'aluMilled', axis: 'z' }, 'aluTurned')).toEqual({ material: 'aluTurned' });
  });
});

describe('resolveLook', () => {
  it('resolves the default looks into the glossy paints of solids and sheets', () => {
    const solid = resolveLook(DEFAULT_SOLID_LOOK);
    expect(solid.base).toEqual(near(linearColor(rgb(0xb8bfcc))));
    expect(solid.metallic).toBe(0);
    expect(solid.roughness).toBe(0.1);
    expect(solid.reflectance).toBeCloseTo(normalReflectance(1.5));
    expect(solid.features).toEqual([]);
    expect(resolveLook(DEFAULT_SHEET_LOOK).base).toEqual(near(linearColor(rgb(0xdbc78c))));
  });

  it('gives a metal its reflectance as base, ignoring a colour', () => {
    const gold = resolveLook({ material: 'gold', color: 0xff0000 });
    expect(gold.metallic).toBe(1);
    expect(gold.base).toEqual(near([1, 0.766, 0.336]));
  });

  it('dyes anodized aluminium under the oxide', () => {
    const anodized = resolveLook({ material: 'anodized', color: 0xffffff });
    expect(anodized.metallic).toBe(1);
    expect(anodized.base).toEqual(near([0.913, 0.921, 0.925]));
    expect(anodized.features).toEqual(['clearcoat', 'grain']);
  });

  it('shows an unknown material as paint in its colour', () => {
    const unknown = resolveLook({ material: 'rust', color: 0x336699 });
    expect(unknown.base).toEqual(near(linearColor(rgb(0x336699))));
    expect(unknown.pattern).toBe(0);
  });

  it('names the features a look needs, the pattern and its direction', () => {
    const brushed = resolveLook({ material: 'aluBrushed', axis: 'z' });
    expect(brushed.pattern).toBe(PATTERN_NUMBERS.brushed);
    expect(brushed.direction).toEqual([0, 0, 1]);
    expect(brushed.features).toEqual(['anisotropy', 'brushed']);
    expect(resolveLook({ material: 'aluMilled' }).features).toEqual(['anisotropy', 'brushed', 'milled']);
    expect(resolveLook({ material: 'carpaint' }).features).toEqual(['clearcoat', 'flakes']);
    const glass = resolveLook({ material: 'glassTinted', color: 0x3d6e8c });
    expect(glass.features).toEqual(['transmission']);
    expect(glass.transmission).toBe(1);
    expect(glass.attenuationColor).toEqual(near(linearColor(rgb(0x3d6e8c))));
  });

  it('gives a print its layer height and build direction, up the y axis by default', () => {
    const pla = resolveLook({ material: 'pla' });
    expect(pla.layer).toBe(0.2);
    expect(pla.direction).toEqual([0, 1, 0]);
    expect(resolveLook({ material: 'pla', layer: 0.05, buildDirection: '-x' })).toMatchObject({
      layer: 0.05,
      direction: [-1, 0, 0],
    });
  });

  it('gives a carbon weave its texture size as the width of a tow', () => {
    expect(resolveLook({ material: 'carbon', scale: 3 }).layer).toBe(3);
  });

  it('clamps settings out of range and ignores values that are not finite', () => {
    expect(resolveLook({ material: 'paint', roughness: 2 }).roughness).toBe(1);
    expect(resolveLook({ material: 'paint', roughness: Number.NaN }).roughness).toBe(0);
    expect(resolveLook({ material: 'pla', layer: 0 }).layer).toBe(MIN_LAYER_HEIGHT);
    expect(resolveLook({ material: 'pla', layer: Number.POSITIVE_INFINITY }).layer).toBe(0.2);
    expect(resolveLook({ material: 'aluMilled', toolDiameter: 0.1 }).toolDiameter).toBe(MIN_TOOL_DIAMETER);
    expect(resolveLook({ material: 'wood', scale: 1e6 }).scale).toBe(2.4 * SCALE_RANGE);
    expect(resolveLook({ material: 'wood', scale: 1e-9 }).scale).toBe(2.4 / SCALE_RANGE);
    expect(resolveLook({ material: 'paint', scale: 5 }).scale).toBe(0);
  });
});

describe('packLook', () => {
  it('writes the record texel by texel at its offset', () => {
    const look = resolveLook({ material: 'aluBrushed', axis: 'y' });
    const out = new Float32Array(LOOK_FLOATS + 4);
    packLook(look, out, 4);
    expect(Array.from(out.slice(0, 4))).toEqual([0, 0, 0, 0]);
    expect(Array.from(out.slice(4, 8))).toEqual(near([...look.base, 1]));
    expect(out[8]).toBeCloseTo(look.roughness);
    expect(out[4 + 16]).toBe(PATTERN_NUMBERS.brushed);
    expect(Array.from(out.slice(4 + 20, 4 + 23))).toEqual([0, 1, 0]);
    expect(() => {
      packLook(look, new Float32Array(LOOK_FLOATS - 1), 0);
    }).toThrow(ViewerBug);
  });
});

describe('lookKey and featureKey', () => {
  it('tells looks apart exactly by their settings', () => {
    expect(lookKey({ material: 'pla', color: 1 })).toBe(lookKey({ color: 1, material: 'pla' }));
    expect(lookKey({ material: 'pla', color: 1 })).not.toBe(lookKey({ material: 'pla', color: 2 }));
    expect(lookKey({ material: 'pla' })).not.toBe(lookKey({ material: 'abs' }));
  });

  it('sorts and joins features once each', () => {
    expect(featureKey(['grain', 'clearcoat', 'grain'])).toBe('clearcoat,grain');
    expect(featureKey([])).toBe('');
  });
});

describe('LookTable', () => {
  it('holds the defaults first and every distinct look once', () => {
    const red: Look = { material: 'plasticGlossy', color: 0xff0000 };
    const table = new LookTable([red, { ...red }, { material: 'glass' }]);
    expect(table.count).toBe(4);
    expect(table.rowOf(DEFAULT_SOLID_LOOK)).toBe(SOLID_LOOK_ROW);
    expect(table.rowOf(DEFAULT_SHEET_LOOK)).toBe(SHEET_LOOK_ROW);
    expect(table.rowOf(red)).toBe(2);
    expect(table.rowOf({ material: 'glass' })).toBe(3);
    expect(table.data).toHaveLength(4 * LOOK_FLOATS);
    expect(table.transmissive).toBe(true);
    expect(table.features).toBe('transmission');
    expect(() => table.rowOf({ material: 'gold' })).toThrow(ViewerBug);
  });

  it('needs no features and no glass for the defaults alone', () => {
    const table = new LookTable([]);
    expect(table.count).toBe(2);
    expect(table.features).toBe('');
    expect(table.transmissive).toBe(false);
  });
});

describe('colour conversions', () => {
  it('turns linear values back into sRGB, the inverse of the decoding', () => {
    for (const c of [0, 0.002, 0.04, 0.5, 1]) {
      expect(linearToSrgb(linearColor([c, c, c])[0])).toBeCloseTo(c, 6);
    }
    expect(srgbColor(linearColor([0.2, 0.4, 0.6]))).toEqual(near([0.2, 0.4, 0.6]));
  });

  it('packs colours, clamping and rounding each channel', () => {
    expect(packRgb([1, 0.5, 0])).toBe(0xff8000);
    expect(packRgb([2, -1, 0.5])).toBe(0xff0080);
    expect(rgb(packRgb([0.2, 0.4, 0.6]))).toEqual(near([0.2, 0.4, 0.6], 2));
  });
});
