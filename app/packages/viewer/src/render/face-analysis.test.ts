import { describe, expect, it } from 'vitest';

import type { ContourAnalysis, FaceAnalysis, FaceValues, Vec3, ZebraAnalysis } from '../api';
import { ViewerBug } from '../bug';
import { fakeGl } from '../testing/fake-gl';
import { cubeFrame, drawFrame } from '../testing/frames';
import { near } from '../testing/matchers';
import { CURVATURE_FLAT_LIMIT, curvaturePosition, curvatureValue } from './curvature';
import { contourMeasures } from './contours';
import { keepingValues, latticesOf, normalizedAnalysis, stripeAxis } from './face-analysis';
import { luminance } from './materials';
import {
  CONTOUR_BANDS,
  CONTOUR_BANDS_CSS,
  CONTOUR_DARK_INK,
  CONTOUR_INK_LUMINANCE,
  CONTOUR_LIGHT_INK,
  contrast,
  CURVATURE_RAMP,
  CURVATURE_RAMP_CSS,
  cssColor,
  DRAFT_CSS_COLORS,
  DRAFT_POSITIVE,
  SIDE_BACK,
  SIDE_CSS_COLORS,
  SIDE_FRONT,
  STRAIN_LARGEST,
  STRAIN_NONE,
  STRAIN_RAMP_CSS,
  strainCssColor,
} from './palette';
import { Renderer } from './renderer';
import { analysisFragment } from './shaders/analysis';
import { SURFACE_FRAGMENT } from './shaders/surface';
import { STRAIN_LEAST_LARGEST, strainPosition } from './strain';

/** Values of a face of one triangle, each time new ones. */
function faceValues(): FaceValues {
  return { levels: new Uint8Array(1), values: new Float32Array(2) };
}

/** A curvature map of the mean curvature with the given values. */
function curvatureMap(values: ReadonlyMap<number, FaceValues>): FaceAnalysis {
  return { kind: 'curvature', quantity: 'mean', range: { min: -1, max: 1 }, bands: 0, values };
}

/** Zebra stripes on faces without normals of their own. */
const ZEBRA: ZebraAnalysis = {
  kind: 'zebra',
  mode: 'view',
  light: [0, 0, 1],
  stripes: 16,
  width: 0.5,
  turned: false,
  normals: new Map(),
};

describe('keepingValues', () => {
  const sphere = faceValues();
  const plane = faceValues();

  it('keeps the values of a map built anew around the same arrays, with the settings of the new one', () => {
    const before = curvatureMap(new Map([[1, sphere]]));
    const after = { ...curvatureMap(new Map([[1, sphere]])), bands: 4 };
    const kept = keepingValues(before, after);
    expect(kept.kind === 'curvature' && kept.values).toBe(before.kind === 'curvature' && before.values);
    expect(kept.kind === 'curvature' && kept.bands).toBe(4);
  });

  it('takes the new values where a face has other values, or other faces have values', () => {
    const before = curvatureMap(new Map([[1, sphere]]));
    const other = curvatureMap(new Map([[1, plane]]));
    expect(keepingValues(before, other)).toBe(other);
    const more = curvatureMap(
      new Map([
        [1, sphere],
        [2, plane],
      ]),
    );
    expect(keepingValues(before, more)).toBe(more);
  });

  it('takes any other analysis as it is', () => {
    const draft: FaceAnalysis = { kind: 'draft', pull: [0, 0, 1], angle: 0.1, normals: new Map() };
    expect(keepingValues(curvatureMap(new Map()), draft)).toBe(draft);
    const first = curvatureMap(new Map([[1, sphere]]));
    expect(keepingValues(null, first)).toBe(first);
    expect(keepingValues(draft, first)).toBe(first);
  });

  it('keeps the normals between stripes and draft, which both colour by them', () => {
    const draft: FaceAnalysis = { kind: 'draft', pull: [0, 0, 1], angle: 0.1, normals: new Map([[1, sphere]]) };
    const zebra: FaceAnalysis = { ...ZEBRA, normals: new Map([[1, sphere]]) };
    const kept = keepingValues(draft, zebra);
    expect(kept).toEqual(zebra);
    expect(latticesOf(kept)?.values).toBe(draft.normals);
    const other: FaceAnalysis = { ...ZEBRA, normals: new Map([[1, plane]]) };
    expect(keepingValues(draft, other)).toBe(other);
  });
});

describe('latticesOf', () => {
  it('tells the values over the triangles and the numbers of each, none for a tint by points', () => {
    const values = new Map([[1, faceValues()]]);
    expect(latticesOf(curvatureMap(values))).toEqual({ values, components: 2 });
    expect(latticesOf({ ...ZEBRA, normals: values })).toEqual({ values, components: 3 });
    expect(latticesOf(tint(new Map(), 'length'))).toBeNull();
  });
});

/** A strain tint of the given quantity with the given values. */
function tint(map: ReadonlyMap<number, Float32Array>, quantity: 'length' | 'angle'): FaceAnalysis {
  return { kind: 'strain', quantity, largest: 0.05, values: map };
}

describe('keepingValues of a strain tint', () => {
  const values = new Float32Array(4);

  it('keeps the values of a tint built anew around the same arrays, with the settings of the new one', () => {
    const before = tint(new Map([[1, values]]), 'length');
    const kept = keepingValues(before, tint(new Map([[1, values]]), 'angle'));
    expect(kept.kind === 'strain' && kept.quantity).toBe('angle');
    expect(kept.kind === 'strain' && before.kind === 'strain' && kept.values === before.values).toBe(true);
  });

  it('takes the new analysis where the values differ or the previous analysis is of another kind', () => {
    const before = tint(new Map([[1, values]]), 'length');
    const other = tint(new Map([[1, new Float32Array(4)]]), 'length');
    expect(keepingValues(before, other)).toBe(other);
    expect(keepingValues(curvatureMap(new Map([[1, faceValues()]])), before)).toBe(before);
  });
});

describe('strainPosition', () => {
  it('runs from 0 for no change to 1 for the largest, linearly in between', () => {
    expect(strainPosition(0, 0.04)).toBe(0);
    expect(strainPosition(0.01, 0.04)).toBeCloseTo(0.25);
    expect(strainPosition(0.04, 0.04)).toBe(1);
  });

  it('does not tell the sign of a change and stays at 1 beyond the largest', () => {
    expect(strainPosition(-0.01, 0.04)).toBe(strainPosition(0.01, 0.04));
    expect(strainPosition(0.5, 0.04)).toBe(1);
  });

  it('shows no tint for no change even when the largest is 0', () => {
    expect(strainPosition(0, 0)).toBe(0);
    expect(strainPosition(STRAIN_LEAST_LARGEST, 0)).toBe(1);
  });
});

describe('strainCssColor', () => {
  it('runs from the colour of no change to that of the largest, mixed linearly in between', () => {
    expect(strainCssColor(0)).toBe(STRAIN_RAMP_CSS[0]);
    expect(strainCssColor(1)).toBe(STRAIN_RAMP_CSS[1]);
    const [r0, g0, b0] = STRAIN_NONE;
    const [r1, g1, b1] = STRAIN_LARGEST;
    expect(strainCssColor(0.5)).toBe(cssColor([(r0 + r1) / 2, (g0 + g1) / 2, (b0 + b1) / 2]));
  });
});

describe('curvatureValue', () => {
  it('gives each quantity of the principal curvatures', () => {
    expect(curvatureValue(0.5, -0.25, 'gaussian')).toBeCloseTo(-0.125);
    expect(curvatureValue(0.5, -0.25, 'mean')).toBeCloseTo(0.125);
    expect(curvatureValue(0.5, -0.25, 'max')).toBe(0.5);
    expect(curvatureValue(0.5, -0.25, 'min')).toBe(-0.25);
    expect(curvatureValue(0.1, -0.25, 'radius')).toBeCloseTo(4);
  });

  it('gives a flat region an infinite radius', () => {
    expect(curvatureValue(CURVATURE_FLAT_LIMIT / 2, 0, 'radius')).toBe(Number.POSITIVE_INFINITY);
    expect(curvatureValue(CURVATURE_FLAT_LIMIT * 2, 0, 'radius')).toBeCloseTo(1 / (CURVATURE_FLAT_LIMIT * 2));
  });
});

describe('curvaturePosition', () => {
  const range = { min: -2, max: 4 };

  it('puts 0 of a signed range around it in the middle and scales each half on its own', () => {
    expect(curvaturePosition(0, 'mean', range)).toBe(0.5);
    expect(curvaturePosition(-1, 'mean', range)).toBeCloseTo(0.25);
    expect(curvaturePosition(2, 'mean', range)).toBeCloseTo(0.75);
    expect(curvaturePosition(4, 'gaussian', range)).toBe(1);
  });

  it('runs linearly over a range on one side of 0, clamped at its ends', () => {
    expect(curvaturePosition(2, 'max', { min: 1, max: 3 })).toBeCloseTo(0.5);
    expect(curvaturePosition(9, 'max', { min: 1, max: 3 })).toBe(1);
    expect(curvaturePosition(-9, 'max', { min: 1, max: 3 })).toBe(0);
  });

  it('puts small radii at the high end and flat regions nowhere', () => {
    expect(curvaturePosition(1, 'radius', { min: 1, max: 11 })).toBe(1);
    expect(curvaturePosition(11, 'radius', { min: 1, max: 11 })).toBe(0);
    expect(curvaturePosition(Number.POSITIVE_INFINITY, 'radius', { min: 1, max: 11 })).toBeNull();
  });

  it('snaps to the middle of its band', () => {
    expect(curvaturePosition(0.33, 'max', { min: 0, max: 1 }, 10)).toBeCloseTo(0.35);
    expect(curvaturePosition(1, 'max', { min: 0, max: 1 }, 10)).toBeCloseTo(0.95);
  });
});

describe('the colours of the analyses', () => {
  it('gives the legends the colours the shader draws', () => {
    expect(CURVATURE_RAMP_CSS).toEqual(CURVATURE_RAMP.map((c) => cssColor(c)));
    expect(DRAFT_CSS_COLORS.positive).toBe(cssColor(DRAFT_POSITIVE));
    expect(CONTOUR_BANDS_CSS).toEqual(CONTOUR_BANDS.map((c) => cssColor(c)));
    expect(SIDE_CSS_COLORS).toEqual({ front: cssColor(SIDE_FRONT), back: cssColor(SIDE_BACK) });
    expect(STRAIN_RAMP_CSS).toEqual([cssColor(STRAIN_NONE), cssColor(STRAIN_LARGEST)]);
  });
});

/** Contour lines 1 mm apart along z on a box from 2 mm to 6 mm. */
const CONTOURS: ContourAnalysis = {
  kind: 'contours',
  axis: [0, 0, 1],
  distance: 1,
  offset: 0,
  strongEvery: 5,
  width: 1.25,
  color: null,
  banded: true,
  bounds: { min: [0, 0, 2], max: [10, 10, 6] },
};

describe('contrast', () => {
  it('is 1 between equal colours and 21 between black and white, in either order', () => {
    expect(contrast([0.3, 0.5, 0.7], [0.3, 0.5, 0.7])).toBe(1);
    expect(contrast([0, 0, 0], [1, 1, 1])).toBeCloseTo(21, 10);
    expect(contrast([1, 1, 1], [0, 0, 0])).toBeCloseTo(21, 10);
  });
});

/** The ink the shader takes on a colour. */
function inkOn(color: Vec3): Vec3 {
  return luminance(color) >= CONTOUR_INK_LUMINANCE ? CONTOUR_DARK_INK : CONTOUR_LIGHT_INK;
}

describe('the colours of contour lines', () => {
  /** The least contrast of a line to what lies under it: that asked of graphics and large text (WCAG 2). */
  const READABLE = 3;

  it('stand out from faces of every lightness', () => {
    for (let step = 0; step <= 20; step += 1) {
      const grey = [step / 20, step / 20, step / 20] as const;
      const ink = inkOn(grey);
      const other = ink === CONTOUR_DARK_INK ? CONTOUR_LIGHT_INK : CONTOUR_DARK_INK;
      expect(contrast(grey, ink)).toBeGreaterThan(READABLE);
      expect(contrast(grey, ink)).toBeGreaterThanOrEqual(contrast(grey, other));
    }
  });

  it('are the dark ink on every band, which stands out from it', () => {
    for (const band of CONTOUR_BANDS) {
      expect(inkOn(band)).toBe(CONTOUR_DARK_INK);
      expect(contrast(band, CONTOUR_DARK_INK)).toBeGreaterThan(READABLE);
    }
  });
});

describe('contourMeasures', () => {
  it('gives the bands the heights of the model along the axis, from the offset', () => {
    const measures = contourMeasures({ ...CONTOURS, offset: 1 }, [1, 0, 0]);
    expect(measures).toMatchObject({ axis: [0, 0, 1], low: 1, high: 5 });
  });

  it('measures along the line of sight towards the viewer when asked', () => {
    expect(contourMeasures({ ...CONTOURS, axis: 'view' }, [1, 0, 0])).toMatchObject({
      axis: [1, 0, 0],
      low: 0,
      high: 10,
    });
  });

  it('asks for the more rise the farther the model lies from the origin, and for far less than a line shows', () => {
    const close = contourMeasures(CONTOURS, [1, 0, 0]).leastRise;
    const far = contourMeasures({ ...CONTOURS, bounds: { min: [1e4, 0, 2], max: [1.001e4, 10, 6] } }, [1, 0, 0]);
    expect(close).toBeGreaterThan(0);
    expect(close).toBeLessThan(1e-4 * CONTOURS.distance);
    expect(far.leastRise).toBeGreaterThan(100 * close);
  });
});

describe('stripeAxis', () => {
  const zebra: ZebraAnalysis = { ...ZEBRA, mode: 'world', light: [0, 1, 0] };
  const front = { right: [1, 0, 0], up: [0, 0, 1], back: [0, -1, 0] } as const;
  const top = { right: [0, 1, 0], up: [-1, 0, 0], back: [0, 0, 1] } as const;

  it('stays in the world when the view turns, along none of its axes', () => {
    const axis = stripeAxis(zebra, front);
    expect(stripeAxis(zebra, top)).toEqual(axis);
    expect(Math.hypot(...axis)).toBeCloseTo(1, 12);
    expect(Math.max(...axis.map(Math.abs))).toBeLessThan(0.95);
    const turned = stripeAxis({ ...zebra, turned: true }, front);
    expect(turned).toEqual([1, 0, 0]);
    expect(stripeAxis({ ...zebra, turned: true }, top)).toEqual(turned);
  });

  it('turns with the view when the stripes stand with it', () => {
    expect(stripeAxis({ ...zebra, mode: 'view' }, front)).toEqual(front.up);
    expect(stripeAxis({ ...zebra, mode: 'view' }, top)).toEqual(top.up);
    expect(stripeAxis({ ...zebra, mode: 'view', turned: true }, top)).toEqual(top.right);
  });

  it('is the light of isophotes', () => {
    expect(stripeAxis({ ...zebra, mode: 'isophote', turned: true }, top)).toEqual(zebra.light);
  });
});

describe('normalizedAnalysis', () => {
  it('gives the axis of contour lines unit length, and keeps the line of sight and the sides as they are', () => {
    const contours = normalizedAnalysis({ ...CONTOURS, axis: [0, 0, 4] });
    expect(contours.kind === 'contours' ? contours.axis : null).toEqual([0, 0, 1]);
    const along: FaceAnalysis = { ...CONTOURS, axis: 'view' };
    expect(normalizedAnalysis(along)).toBe(along);
    const sides: FaceAnalysis = { kind: 'sides' };
    expect(normalizedAnalysis(sides)).toBe(sides);
  });

  it('rejects contour lines without an axis, a distance or a width', () => {
    expect(() => normalizedAnalysis({ ...CONTOURS, axis: [0, 0, 0] })).toThrow(ViewerBug);
    expect(() => normalizedAnalysis({ ...CONTOURS, distance: 0 })).toThrow(ViewerBug);
    expect(() => normalizedAnalysis({ ...CONTOURS, distance: Number.NaN })).toThrow(ViewerBug);
    expect(() => normalizedAnalysis({ ...CONTOURS, width: 0 })).toThrow(ViewerBug);
  });

  it('gives the directions unit length and keeps the rest', () => {
    const zebra = normalizedAnalysis({
      kind: 'zebra',
      mode: 'isophote',
      light: [0, 0, 3],
      stripes: 8,
      width: 0.5,
      turned: false,
      normals: new Map(),
    });
    expect(zebra.kind === 'zebra' ? zebra.light : null).toEqual(near([0, 0, 1]));
    const draft = normalizedAnalysis({ kind: 'draft', pull: [2, 0, 0], angle: 0.1, normals: new Map() });
    expect(draft.kind === 'draft' ? draft.pull : null).toEqual(near([1, 0, 0]));
    const curvature: FaceAnalysis = {
      kind: 'curvature',
      quantity: 'mean',
      range: { min: -1, max: 1 },
      bands: 0,
      values: new Map(),
    };
    expect(normalizedAnalysis(curvature)).toBe(curvature);
  });

  it('rejects a direction without length', () => {
    expect(() => normalizedAnalysis({ kind: 'draft', pull: [0, 0, 0], angle: 0, normals: new Map() })).toThrow(
      ViewerBug,
    );
  });
});

describe('the analyses of a renderer', () => {
  const draft: FaceAnalysis = { kind: 'draft', pull: [0, 0, 1], angle: 0.05, normals: new Map() };

  it('keeps the shading of the faces until the variant of the analysis is ready, then colours them by it', () => {
    let ready = false;
    const fragment = analysisFragment('draft');
    const fake = fakeGl({ parallel: true, complete: (source) => source !== fragment || ready });
    const renderer = new Renderer(fake.gl, 'full', 'light');
    const frame = { ...cubeFrame(fake.gl), analysis: draft };
    drawFrame(renderer, frame);
    drawFrame(renderer, frame);
    drawFrame(renderer, frame);
    expect(fake.used).toContain(SURFACE_FRAGMENT);
    expect(fake.used).not.toContain(fragment);
    ready = true;
    fake.used.length = 0;
    drawFrame(renderer, frame);
    expect(fake.used).toContain(fragment);
    expect(fake.used).not.toContain(SURFACE_FRAGMENT);
  });

  it.each<FaceAnalysis>([CONTOURS, { ...CONTOURS, axis: 'view', color: [1, 0, 0] }, { kind: 'sides' }])(
    'colours the faces by contour lines and by their sides',
    (analysis) => {
      const fake = fakeGl({ parallel: true, complete: () => true });
      const renderer = new Renderer(fake.gl, 'full', 'light');
      const frame = { ...cubeFrame(fake.gl), analysis };
      drawFrame(renderer, frame);
      drawFrame(renderer, frame);
      fake.used.length = 0;
      drawFrame(renderer, frame);
      expect(fake.used).toContain(analysisFragment(analysis.kind));
      expect(fake.used).not.toContain(SURFACE_FRAGMENT);
    },
  );

  it('draws the ghost in the analysis, faint behind the model and opaque before it', () => {
    const fake = fakeGl({ parallel: true, complete: () => true });
    const renderer = new Renderer(fake.gl, 'full', 'light');
    const frame = cubeFrame(fake.gl);
    const ghost = cubeFrame(fake.gl).active?.buffers ?? null;
    const analysed = { ...frame, analysis: draft, ghost };
    drawFrame(renderer, analysed);
    drawFrame(renderer, analysed);
    fake.used.length = 0;
    drawFrame(renderer, analysed);
    // The model, then the ghost twice.
    expect(fake.used.filter((source) => source === analysisFragment('draft'))).toHaveLength(3);
  });
});
