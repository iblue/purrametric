// Tests of what the X-Ray writes: the numbers of every kind of Surface and Curve, splines direction by direction, and
// the text that is copied in full precision.
import type { SplineDirection, XrayCurve, XrayDetail, XraySurface } from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import { type MessageKey, translate } from '../../i18n/i18n';
import { type RowGroup, rowsText, xrayRows } from './xray-rows';

const t = (key: MessageKey, values?: Parameters<typeof translate>[2]) => translate('en', key, values);
const ROWS = xrayRows('en', t);

const LINE: XrayCurve = { type: 'line', origin: [0, 0, 0], direction: [1, 0, 0] };

/** A cubic with the inner knots 0.25, once, and 0.5, twice. */
const CUBIC: SplineDirection = {
  degree: 3,
  spans: 3,
  count: 7,
  closure: 'open',
  range: [0, 1],
  knots: [
    { value: 0, multiplicity: 4, continuity: null },
    { value: 0.25, multiplicity: 1, continuity: 2 },
    { value: 0.5, multiplicity: 2, continuity: 1 },
    { value: 1, multiplicity: 4, continuity: null },
  ],
};

/** A Bézier line. */
const LINEAR: SplineDirection = {
  degree: 1,
  spans: 1,
  count: 2,
  closure: 'closed',
  range: [0, 2],
  knots: [
    { value: 0, multiplicity: 2, continuity: null },
    { value: 2, multiplicity: 2, continuity: null },
  ],
};

function face(surface: XraySurface): XrayDetail {
  return {
    type: 'face',
    surface,
    cover: surface.type === 'nurbs' ? 'trimmed' : null,
    alongNormal: false,
    body: 1,
    solid: true,
    loops: [],
    tolerance: 0.00012345,
  };
}

function edge(curve: XrayCurve): XrayDetail {
  return {
    type: 'edge',
    curve,
    range: [0, 10],
    length: 10,
    tolerance: { value: 1e-6, own: true },
    joint: 'sharp',
    faces: [],
    vertices: [],
  };
}

/** The shown values of the rows of `groups` by their labels; of a label that occurs again the first. */
function shown(groups: readonly RowGroup[]): ReadonlyMap<string, readonly string[]> {
  const rows = groups.flatMap((group) => group.rows);
  return new Map(rows.toReversed().map((row) => [row.label, row.cells.map((cell) => cell.shown)]));
}

describe('xrayRows', () => {
  it('names every kind of Surface with the numbers that define it', () => {
    const constant = { min: 2, max: 2 };
    const at = [1, 2, 3] satisfies [number, number, number];
    const up = [0, 0, 1] satisfies [number, number, number];
    const cases: readonly (readonly [XraySurface, string, string, string])[] = [
      [{ type: 'plane', origin: at, normal: up }, 'Plane', 'Origin', '1.000 · 2.000 · 3.000'],
      [{ type: 'cylinder', origin: at, axis: up, radius: 4 }, 'Cylinder', 'Radius', '4.000 mm'],
      [
        { type: 'cone', apex: at, origin: at, axis: up, halfAngle: Math.PI / 4, radius: 4 },
        'Cone',
        'Half angle',
        '45.00 °',
      ],
      [{ type: 'sphere', center: at, radius: 4 }, 'Sphere', 'Radius', '4.000 mm'],
      [{ type: 'torus', center: at, axis: up, major: 4, minor: 1 }, 'Torus', 'Minor radius', '1.000 mm'],
      [{ type: 'extrusion', direction: up, profile: LINE }, 'Extruded surface', 'Direction', '0 · 0 · 1'],
      [
        { type: 'blend', section: { type: 'arc', size: { type: 'radius', radius: constant } } },
        'Blend',
        'Radius',
        '2.000 mm',
      ],
      [
        { type: 'blend', section: { type: 'arc', size: { type: 'width', width: { min: 1, max: 3 } } } },
        'Blend',
        'Width',
        '1.000 mm – 3.000 mm',
      ],
      [
        { type: 'blend', section: { type: 'conic', size: { type: 'radius', radius: constant }, rho: constant } },
        'Blend',
        'Cross section',
        'conic',
      ],
      [
        {
          type: 'blend',
          section: { type: 'curvature', size: { type: 'radius', radius: constant }, shape: 0.5, g3: true },
        },
        'Blend',
        'Cross section',
        'curvature continuous (G3)',
      ],
      [
        { type: 'blend', section: { type: 'chamfer', left: constant, right: constant } },
        'Blend',
        'Offset left',
        '2.000 mm',
      ],
      [
        { type: 'blend', section: { type: 'chamferLengths', left: 1, right: 2 } },
        'Blend',
        'Distance right',
        '2.000 mm',
      ],
      [
        { type: 'blend', section: { type: 'chamferAngle', length: 1, angle: Math.PI / 6 } },
        'Blend',
        'Angle',
        '30.00 °',
      ],
      [
        { type: 'sweep', profile: LINE, path: LINE, twist: { type: 'turns', turns: 1, runs: 2 } },
        'Swept surface',
        'Twist',
        'Turns: 1, rounds: 2',
      ],
      [{ type: 'loft', sections: 3 }, 'Lofted surface', 'Sections', '3'],
      [{ type: 'guidedLoft', sections: 3, guides: 2 }, 'Guided loft surface', 'Guides', '2'],
      [
        { type: 'offset', distance: -0.5, base: { type: 'sphere', center: at, radius: 4 } },
        'Offset surface',
        'Distance',
        '-0.500 mm',
      ],
    ];
    for (const [surface, kind, label, value] of cases) {
      const rows = shown(ROWS.geometry(face(surface)));
      expect(rows.get('Kind')).toEqual([kind]);
      expect(rows.get(label)?.map((text) => text.trim())).toEqual([value]);
      expect(rows.get('Outside')).toEqual(['against U × V']);
    }
  });

  it('puts the directions of a NURBS surface side by side, and their knots apart', () => {
    const patch = face({ type: 'nurbs', u: CUBIC, v: LINEAR, rational: false });
    const groups = ROWS.geometry(patch);
    expect(groups.map((group) => group.columns)).toContainEqual(['U', 'V']);
    const rows = shown(groups);
    expect(rows.get('Kind')).toEqual(['NURBS surface']);
    expect(rows.get('Degree')).toEqual(['3', '1']);
    expect(rows.get('Spans')).toEqual(['3', '1']);
    expect(rows.get('Control points')).toEqual(['7', '2']);
    // The least continuity of the inner knots; one polynomial has none to lose.
    expect(rows.get('Continuity inside')).toEqual(['C1', 'C∞']);
    expect(rows.get('Ends')).toEqual(['open', 'closed']);
    const knots = shown(ROWS.knots(patch));
    expect(knots.get('U')).toEqual(['0 ×4; 0.25; 0.5 ×2 (C1); 1 ×4']);
    expect(knots.get('V')).toEqual(['0 ×2; 2 ×2']);
    expect(rows.get('The face covers')).toEqual(['a trimmed part of the patch']);
  });

  it('counts every knot of a periodic direction as an inner one', () => {
    const periodic: SplineDirection = {
      ...CUBIC,
      closure: 'periodic',
      knots: [
        { value: 0, multiplicity: 2, continuity: 1 },
        { value: 1, multiplicity: 1, continuity: 2 },
      ],
    };
    const rows = shown(ROWS.geometry(edge({ type: 'nurbs', t: periodic, rational: true })));
    expect(rows.get('Continuity inside')).toEqual(['C1']);
    expect(rows.get('Rational')).toEqual(['yes']);
  });

  it('gives the knots of the splines a Surface is made from, and none for a geometry without a spline', () => {
    const spline: XrayCurve = { type: 'nurbs', t: CUBIC, rational: false };
    const patch: XraySurface = { type: 'nurbs', u: CUBIC, v: LINEAR, rational: false };
    const captions = (detail: XrayDetail) => ROWS.knots(detail).map((group) => group.caption);
    expect(captions(edge(spline))).toEqual([null]);
    expect(captions(face({ type: 'extrusion', direction: [0, 0, 1], profile: spline }))).toEqual(['Profile']);
    const twist = { type: 'turns', turns: 0, runs: 1 } as const;
    expect(captions(face({ type: 'sweep', profile: LINE, path: spline, twist }))).toEqual(['Path']);
    expect(ROWS.knots(face({ type: 'offset', distance: 1, base: patch }))).toEqual(ROWS.knots(face(patch)));
    expect(captions(edge(LINE))).toEqual([]);
    expect(captions(face({ type: 'loft', sections: 2 }))).toEqual([]);
  });

  it('names every kind of Curve, with the length of the Edge first', () => {
    const at = [1, 2, 3] satisfies [number, number, number];
    const up = [0, 0, 1] satisfies [number, number, number];
    const cases: readonly (readonly [XrayCurve, string, string, string])[] = [
      [LINE, 'Line', 'Direction', '1 · 0 · 0'],
      [{ type: 'circle', center: at, axis: up, radius: 4 }, 'Circle', 'Radius', '4.000 mm'],
      [
        { type: 'ellipse', center: at, axis: up, direction: up, major: 4, minor: 2 },
        'Ellipse',
        'Major radius',
        '4.000 mm',
      ],
      [{ type: 'onSurface', surface: 'torus' }, 'Curve on a surface', 'Surface', 'Torus'],
    ];
    for (const [curve, kind, label, value] of cases) {
      const groups = ROWS.geometry(edge(curve));
      expect(groups[0]?.rows[0]?.label).toBe('Length');
      const rows = shown(groups);
      expect(rows.get('Kind')).toEqual([kind]);
      expect(rows.get(label)).toEqual([value]);
    }
  });

  it('shows a tolerance with its leading digits and where it comes from, and the mesh with its quality', () => {
    expect(shown(ROWS.accuracy(face({ type: 'loft', sections: 2 }))).get('Largest of its edges')).toEqual([
      '0.000123 mm',
    ]);
    const rows = shown(ROWS.accuracy(edge(LINE)));
    expect(rows.get('Tolerance')).toEqual(['0.000001 mm']);
    expect(rows.get('Where it comes from')).toEqual(['its own']);
    const size = { type: 'face', points: 1234, boundary: 10, triangles: 2, complete: false } as const;
    const mesh = shown(ROWS.mesh({ chord: 0.01, angle: 0.2, held: false, size }));
    expect(mesh.get('Points')).toEqual(['1,234']);
    expect(mesh.get('Meets the quality')).toEqual(['no']);
    expect(mesh.get('Shown in the view')).toBeDefined();
  });
});

describe('rowsText', () => {
  it('writes a line per row with every number in full precision', () => {
    const third = 1 / 3;
    const text = rowsText(
      ROWS.geometry(face({ type: 'cylinder', origin: [third, 0, 0], axis: [0, 0, 1], radius: third })),
    );
    expect(text).toContain(`Radius\t${String(third)} mm`);
    expect(text).toContain(`Origin\t${String(third)}; 0; 0`);
  });

  it('heads the columns of the directions', () => {
    const text = rowsText(ROWS.geometry(face({ type: 'nurbs', u: CUBIC, v: LINEAR, rational: false })));
    expect(text).toContain('\tU\tV\nDegree\t3\t1');
  });
});
