// Tests of the control points of an Edit Curve in the 3D view: which move a drag changes and in which axes, the frame
// of the manipulator at a control point, the plane a knob is dragged in, what a drag makes of the offset, which handle
// the pointer takes, and what is drawn.
import type { EditCurveView, Revived } from '@purrametric/protocol';
import { type OverlayContext, strainCssColor } from '@purrametric/viewer/api';
import { silentContext } from '@purrametric/viewer/testing';
import { describe, expect, it } from 'vitest';

import { newEditCurve, newMove } from '../features/edit-curve-feature';
import type { SpecOf } from '../features/feature-module';
import {
  axesOf,
  controlPointsController,
  frameAt,
  handleAt,
  moveOf,
  type PageControlPoints,
  pageControlPoints,
  paintControlPoints,
} from './control-points';
import { HANDLE_LENGTH_PX, type Handle, type ManipulatorFrame, type Projection, SQUARE_FROM } from './manipulator';
import { draggedOffset, knobPlane, type OffsetDrag } from './offset-drag';
import { KNOB_HIT_PX, MARK_HOVER_COLOR, markColor } from './knob';
import { draggedPage, pointerAt } from './dragged-page.fixture';

type EditCurveSpec = SpecOf<'editCurve'>;

/** The axes of the world. */
const WORLD: ManipulatorFrame['axes'] = [
  [1, 0, 0],
  [0, 1, 0],
  [0, 0, 1],
];

/** The view from above, ten pixels per millimetre: the world's x to the right, its y up the screen. */
const TOP_VIEW: Projection = (point) => ({ x: 10 * point[0], y: -10 * point[1] });

/** The size of a CSS pixel on the model in `TOP_VIEW`, in mm. */
const PIXEL = 0.1;

/** The frame of the base everywhere: the tangent along x, the normal along z (along the view), the binormal against y. */
const CURVE_FRAME: ManipulatorFrame['axes'] = [
  [1, 0, 0],
  [0, 0, 1],
  [0, -1, 0],
];

/** The report of three control points on the x axis, the middle one lifted by 1 in y. */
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
  frames: [CURVE_FRAME, CURVE_FRAME, CURVE_FRAME],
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

/** Where the middle control point is seen. */
const MIDDLE = { x: 50, y: -10 } as const;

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
    expect(axesOf(REPORT, curve, 1)).toEqual(CURVE_FRAME);
    // Without a move, those of the world, which a new move takes.
    expect(axesOf(REPORT, null, 1)).toEqual(WORLD);
  });
});

describe('frameAt', () => {
  it('stands at the edited point in the axes of the move a drag changes, those of the world without one', () => {
    expect(frameAt(FOUND, 1)).toEqual({ origin: [5, 1, 0], axes: CURVE_FRAME });
    expect(frameAt(FOUND, 0)).toEqual({ origin: [0, 0, 0], axes: WORLD });
    expect(frameAt(FOUND, 3)).toBeNull();
  });
});

describe('knobPlane', () => {
  it('is the plane of the two axes seen broadest, without the one along the view', () => {
    expect(knobPlane(TOP_VIEW, { origin: [0, 0, 0], axes: WORLD })).toEqual({ kind: 'plane', axes: [0, 1] });
    // The normal of the curve's frame runs along the view from above.
    expect(knobPlane(TOP_VIEW, { origin: [0, 0, 0], axes: CURVE_FRAME })).toEqual({ kind: 'plane', axes: [2, 0] });
  });
});

/** A drag of the offset of a move of the middle control point, by `handle` in the frame with `axes`. */
function drag(handle: Handle, axes = WORLD, offset: OffsetDrag['offset'] = [0, 1, 0]): OffsetDrag {
  return { handle, frame: { origin: [5, 1, 0], axes }, grab: MIDDLE, offset };
}

describe('draggedOffset', () => {
  it('changes the component of an arrow by the travel along its axis, on the steps of a length', () => {
    // 3 mm to the right, and across the axis, which counts for nothing.
    expect(draggedOffset(TOP_VIEW, drag({ kind: 'move', axis: 0 }), { x: 80, y: 40 })).toEqual([3, 1, 0]);
    // 2.4 mm to the right: the nearest step of a length.
    expect(draggedOffset(TOP_VIEW, drag({ kind: 'move', axis: 0 }), { x: 74, y: -10 })).toEqual([2, 1, 0]);
    // 1 mm up the screen along y.
    expect(draggedOffset(TOP_VIEW, drag({ kind: 'move', axis: 1 }), { x: 50, y: -20 })).toEqual([0, 2, 0]);
  });

  it('keeps the components the handle does not move as they were, off the steps too', () => {
    const typed = drag({ kind: 'move', axis: 1 }, WORLD, [0.37, 1, 0.5]);
    expect(draggedOffset(TOP_VIEW, typed, { x: 50, y: -20 })).toEqual([0.37, 2, 0.5]);
  });

  it('changes the two components of a plane by the travel in it, in the axes of the frame', () => {
    expect(draggedOffset(TOP_VIEW, drag({ kind: 'plane', axes: [0, 1] }), { x: 70, y: -40 })).toEqual([2, 4, 0]);
    // In the frame of the curve, the binormal runs against the world's y.
    const curve = drag({ kind: 'plane', axes: [2, 0] }, CURVE_FRAME);
    expect(draggedOffset(TOP_VIEW, curve, { x: 70, y: -40 })).toEqual([2, 1, -3]);
  });

  it('gives no value for a plane seen edge on', () => {
    const edgeOn = drag({ kind: 'plane', axes: [1, 2] }, CURVE_FRAME);
    expect(draggedOffset(TOP_VIEW, edgeOn, { x: 70, y: -40 })).toBeNull();
  });
});

/** The handle at `(x, y)` from the middle control point, the point `selected` carrying the manipulator. */
function at(x: number, y: number, selected: number | null = 1) {
  return handleAt(TOP_VIEW, PIXEL, FOUND, selected, { x: MIDDLE.x + x, y: MIDDLE.y + y });
}

describe('handleAt', () => {
  it('takes a knob first, then the arrows and squares of the manipulator at the selected point', () => {
    // The knob of the selected point lies where its arrows start.
    expect(at(1, 1)).toEqual({ kind: 'knob', point: 1 });
    // The tangent to the right, the binormal down the screen; the normal runs along the view and has no handle.
    expect(at(HANDLE_LENGTH_PX, 0)).toEqual({ kind: 'manipulator', point: 1, handle: { kind: 'move', axis: 0 } });
    expect(at(0, HANDLE_LENGTH_PX)).toEqual({ kind: 'manipulator', point: 1, handle: { kind: 'move', axis: 2 } });
    const square = HANDLE_LENGTH_PX * SQUARE_FROM + 2;
    expect(at(square, square)).toEqual({ kind: 'manipulator', point: 1, handle: { kind: 'plane', axes: [2, 0] } });
  });

  it('takes no manipulator without a selected point, and nothing far from every handle', () => {
    expect(at(HANDLE_LENGTH_PX, 0, null)).toBeNull();
    expect(at(-25, -KNOB_HIT_PX - 20)).toBeNull();
  });
});

/** The colours of the strokes painting the control points with `selected` carrying the manipulator. */
function strokes(selected: number | null, hot: number | null = null): readonly string[] {
  const drawn: string[] = [];
  const methods = { strokeStyle: '', stroke: () => drawn.push(methods.strokeStyle) };
  const overlay: OverlayContext = {
    context: silentContext(methods),
    project: TOP_VIEW,
    pixel: PIXEL,
    occluded: () => false,
    theme: 'light',
  };
  paintControlPoints(overlay, FOUND, selected, hot, null, null);
  return drawn;
}

/** The colours the knobs are filled in, without a selected point, with control point `hot` hovered. */
function knobs(hot: number | null): readonly string[] {
  const filled: string[] = [];
  const methods = { fillStyle: '', fill: () => filled.push(methods.fillStyle) };
  paintControlPoints(
    { context: silentContext(methods), project: TOP_VIEW, pixel: PIXEL, occluded: () => false, theme: 'light' },
    FOUND,
    null,
    hot,
    null,
    null,
  );
  return filled;
}

describe('paintControlPoints', () => {
  it('draws the two polygons, the curve tinted by its deviation and a knob per control point', () => {
    const plain = strokes(null);
    // The base, two segments of the tinted curve, the edited polygon, three knobs.
    expect(plain.length).toBe(1 + 2 + 1 + 3);
    // The tint of the curve runs from no deviation to the largest.
    expect(plain[1]).toBe(strainCssColor(1));
  });

  it('draws the manipulator at the selected point on top', () => {
    expect(strokes(1).length).toBeGreaterThan(strokes(null).length);
  });

  it('fills the knob of the hovered control point in the colour of the hover, the others in that of the marks', () => {
    expect(knobs(null)).toEqual([markColor('light'), markColor('light'), markColor('light')]);
    expect(knobs(1)).toEqual([markColor('light'), MARK_HOVER_COLOR, markColor('light')]);
  });
});

/** The page without moves, its control points where the base has them. */
function openedPage() {
  const spec = newEditCurve({ kind: 'edge', name: 4 });
  const edit = { ...REPORT, points: REPORT.base, moves: [] };
  const page = draggedPage(spec, {
    curve: { pieces: 1, corners: 0, length: 10, closed: false, direction: null, fit: null, edit },
  });
  const moves = () => {
    const now = page.shown();
    return now.type === 'editCurve' ? now.moves : [];
  };
  return { ...page, spec, moves, handles: controlPointsController(page) };
}

describe('controlPointsController', () => {
  it('selects a control point by a press alone, which changes nothing', () => {
    const { handles, moves, spec, shown } = openedPage();
    expect(handles.pointerDown(pointerAt(5, 0))).toBe(true);
    expect(handles.pointerMove(pointerAt(5, 0))).toBe(true);
    expect(handles.pointerUp()).toBe(true);
    expect(moves()).toEqual([]);
    expect(shown()).toBe(spec);
    handles.dispose();
  });

  it('adds one move by a drag, which every step of it changes', () => {
    const { handles, moves } = openedPage();
    handles.pointerDown(pointerAt(5, 0));
    handles.pointerMove(pointerAt(5, 40));
    handles.pointerMove(pointerAt(25, 60));
    handles.pointerUp();
    expect(moves()).toEqual([{ ...newMove(1, 3, 0.5), offset: [20, 60, 0] }]);
    handles.dispose();
  });
});
