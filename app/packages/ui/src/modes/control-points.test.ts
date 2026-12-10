// Tests of the control points of an Edit Curve in the 3D view: which move a drag changes and along which axes, where
// the arrows of the axes stand, what a drag of an arrow or of a knob makes of the offset, which handle the pointer
// takes, and what is drawn.
import type { EditCurveView, Revived } from '@purrametric/protocol';
import { strainCssColor, type Vec3 } from '@purrametric/viewer/api';
import { silentContext } from '@purrametric/viewer/testing';
import { describe, expect, it } from 'vitest';

import { newEditCurve, newMove } from '../features/edit-curve-feature';
import type { SpecOf } from '../features/feature-module';
import {
  AXIS_ARROW_PX,
  arrowTips,
  axesOf,
  axisSteps,
  type ControlDrag,
  draggedOffset,
  handleAt,
  type HandleView,
  moveOf,
  type PageControlPoints,
  pageControlPoints,
  paintControlPoints,
  planeAxes,
  seenEndOn,
} from './control-points';
import { KNOB_HIT_PX } from './parameter-marks';

type EditCurveSpec = SpecOf<'editCurve'>;

/** The axes of the world. */
const WORLD: readonly [Vec3, Vec3, Vec3] = [
  [1, 0, 0],
  [0, 1, 0],
  [0, 0, 1],
];

/**
 * The view from above, ten pixels per millimetre: the world's x to the right, its y up the screen, its z towards the
 * viewer; the pointer meets the plane of a frame where it lies above the point, as a parallel projection does.
 */
const TOP_VIEW: HandleView = {
  project(point) {
    const [x, y] = point;
    return { x: 10 * x, y: -10 * y };
  },
  pointInFrame(at, frame) {
    // The point of the plane of the frame seen at `at`: its world x and y, its z from the plane's equation.
    const [x, y] = [at.x / 10, -at.y / 10];
    const { origin, x: fx, y: fy, z: fz } = frame;
    if (Math.abs(fz[2]) < 1e-9) {
      return null;
    }
    const z = origin[2] - (fz[0] * (x - origin[0]) + fz[1] * (y - origin[1])) / fz[2];
    const d = [x - origin[0], y - origin[1], z - origin[2]] as const;
    const dot = (a: Vec3) => a[0] * d[0] + a[1] * d[1] + a[2] * d[2];
    return [dot(fx), dot(fy), dot(fz)];
  },
};

/** The report of three control points on the x axis, the middle one lifted by 1 in y, in the curve frame turned. */
const REPORT: Revived<EditCurveView> = {
  degree: 2,
  base: [
    [0, 0, 0],
    [5, 0, 0],
    [10, 0, 0],
  ],
  points: [
    [0, 0, 0],
    [5, 1, 0],
    [10, 0, 0],
  ],
  weights: [1, 1, 1],
  shares: [0, 0.5, 1],
  // The frame of the base: the tangent along x, the normal along z, the binormal against y.
  frames: [0, 1, 2].map(
    () =>
      [
        [1, 0, 0],
        [0, 0, 1],
        [0, -1, 0],
      ] as const,
  ),
  moves: [
    { point: 1, byPlace: false },
    { point: 1, byPlace: false },
    { point: 2, byPlace: false },
  ],
  corners: [],
  baseDeviation: 0,
  editedDeviation: 1,
  deviations: [
    { at: [0, 0, 0], deviation: 0 },
    { at: [5, 0.5, 0], deviation: 1 },
    { at: [10, 0, 0], deviation: 0 },
  ],
  reached: true,
};

/** Three moves: two of the middle point, the second in the curve's frame, and an inactive one of the last point. */
const SPEC: EditCurveSpec = {
  ...newEditCurve({ kind: 'edge', name: 4 }),
  moves: [
    { ...newMove(1, 3, 0.5), offset: [0, 1, 0] },
    { ...newMove(1, 3, 0.5), frame: 'Curve' },
    { ...newMove(2, 3, 1), active: false },
  ],
};

const FOUND: PageControlPoints = { spec: SPEC, report: REPORT };

describe('pageControlPoints', () => {
  it('is none without an Edit Curve page with a preview', () => {
    expect(pageControlPoints({ mode: { kind: 'model' } })).toBeNull();
  });
});

describe('moveOf', () => {
  it('is the last active move acting on the control point, none for a point without one', () => {
    expect(moveOf(SPEC, REPORT, 1)).toBe(1);
    expect(moveOf(SPEC, REPORT, 0)).toBeNull();
    // An inactive move does not take a drag.
    expect(moveOf(SPEC, REPORT, 2)).toBeNull();
  });
});

describe('axesOf', () => {
  it('are those of the world, or the frame of the base at the point as the kernel reports it', () => {
    const [world, curve] = SPEC.moves;
    if (world === undefined || curve === undefined) {
      throw new Error('two moves');
    }
    expect(axesOf(REPORT, world, 1)).toEqual(WORLD);
    expect(axesOf(REPORT, curve, 1)).toEqual(REPORT.frames[1]);
  });
});

describe('the axes on the screen', () => {
  it('show each unit as far as the view shows a millimetre, an axis along the view not at all', () => {
    const steps = axisSteps(TOP_VIEW, [0, 0, 0], WORLD);
    expect(steps).toEqual([
      { x: 10, y: 0 },
      { x: 0, y: -10 },
      { x: 0, y: 0 },
    ]);
    expect(seenEndOn(steps[0], steps)).toBe(false);
    expect(seenEndOn(steps[2], steps)).toBe(true);
  });

  it('end their arrows a fixed length from the point, none for an axis seen end on', () => {
    const [x, y, z] = arrowTips(TOP_VIEW, [1, 1, 0], WORLD);
    expect(x).toEqual({ x: 10 + AXIS_ARROW_PX, y: -10 });
    expect(y).toEqual({ x: 10, y: -10 - AXIS_ARROW_PX });
    expect(z).toBeNull();
  });

  it('give a drag of a point the two axes seen broadest, without the one along the view', () => {
    expect(planeAxes(axisSteps(TOP_VIEW, [0, 0, 0], WORLD))).toEqual([0, 1]);
    // The frame of the curve from above: its normal runs along the view.
    expect(planeAxes(axisSteps(TOP_VIEW, [0, 0, 0], REPORT.frames[0] ?? WORLD))).toEqual([0, 2]);
  });
});

/** A drag of the middle control point of `REPORT` by its first move, of the components `components` in `axes`. */
function drag(components: ControlDrag['components'], axes = WORLD): ControlDrag {
  return { move: 0, point: 1, components, axes, at: [5, 1, 0], grab: { x: 50, y: -10 }, offset: [0, 1, 0] };
}

describe('draggedOffset', () => {
  it('changes one component by the length the pointer moved along its axis, on the steps of a length', () => {
    // 3 mm to the right, and across the axis, which counts for nothing.
    expect(draggedOffset(TOP_VIEW, drag([0]), { x: 80, y: 40 })).toEqual([3, 1, 0]);
    // 2.4 mm to the right: the nearest step of a length.
    expect(draggedOffset(TOP_VIEW, drag([0]), { x: 74, y: -10 })).toEqual([2, 1, 0]);
    // 1 mm up the screen along y.
    expect(draggedOffset(TOP_VIEW, drag([1]), { x: 50, y: -20 })).toEqual([0, 2, 0]);
  });

  it('gives no value along an axis seen end on', () => {
    expect(draggedOffset(TOP_VIEW, drag([2]), { x: 80, y: -10 })).toBeNull();
  });

  it('moves a point in the plane of two axes by where the pointer meets it', () => {
    expect(draggedOffset(TOP_VIEW, drag([0, 1]), { x: 70, y: -40 })).toEqual([2, 4, 0]);
    // In the frame of the curve, the binormal runs against the world's y.
    const curve = REPORT.frames[1] ?? WORLD;
    expect(draggedOffset(TOP_VIEW, drag([0, 2], curve), { x: 70, y: -40 })).toEqual([2, 1, -3]);
  });
});

describe('handleAt', () => {
  it('takes the tip of an arrow before a knob, and a knob within its reach', () => {
    // The middle point lies at (50, -10); its move in the curve's frame shows the tangent and the binormal.
    expect(handleAt(TOP_VIEW, FOUND, { x: 50 + AXIS_ARROW_PX, y: -10 })).toEqual({
      kind: 'arrow',
      point: 1,
      move: 1,
      axis: 0,
    });
    expect(handleAt(TOP_VIEW, FOUND, { x: 50, y: -10 + AXIS_ARROW_PX })).toEqual({
      kind: 'arrow',
      point: 1,
      move: 1,
      axis: 2,
    });
    expect(handleAt(TOP_VIEW, FOUND, { x: 1, y: 1 })).toEqual({ kind: 'knob', point: 0 });
    expect(handleAt(TOP_VIEW, FOUND, { x: 100 + KNOB_HIT_PX + 1, y: 0 })).toBeNull();
  });
});

describe('paintControlPoints', () => {
  it('draws the two polygons, the tinted curve, the arrows of the moved point and a knob per control point', () => {
    const strokes: string[] = [];
    const methods = { strokeStyle: '', stroke: () => strokes.push(methods.strokeStyle) };
    const context = silentContext(methods);
    paintControlPoints({ context, project: TOP_VIEW.project, pixel: 0.1 }, FOUND, null);
    // The base, two segments of the tinted curve, the edited polygon, two arrows with their knobs, three knobs.
    expect(strokes.length).toBe(1 + 2 + 1 + 2 * 2 + 3);
    // The tint of the curve runs from no deviation to the largest.
    expect(strokes[1]).toBe(strainCssColor(1));
  });
});
