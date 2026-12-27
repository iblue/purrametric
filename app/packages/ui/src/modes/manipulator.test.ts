import type { ScreenPoint } from '@purrametric/viewer/api';
import { describe, expect, it } from 'vitest';

import {
  ASIDE_PX,
  type AxisIndex,
  centreBoxAside,
  HANDLE_LENGTH_PX,
  handleAt,
  handleBesideCentre,
  handles,
  type ManipulatorFrame,
  MIN_AXIS_PX,
  MIN_GRAB_PX,
  MIN_SCALE,
  moveAlong,
  moveInPlane,
  offeredHandles,
  otherAxes,
  type Projection,
  remainingAxis,
  sameHandle,
  scaleAbout,
  scaleAlong,
  screenAngle,
  screenPerMillimetre,
  shiftOf,
  shifting,
  type ShownHandle,
  shownHandles,
  towardViewer,
  turnAbout,
  turnBetween,
  type Vec,
  viewAxes,
  WORLD_FRAME_AXES,
} from './manipulator';

/** A view from above: x to the right, y up the screen, z toward the viewer; one millimetre is one pixel. */
const FROM_ABOVE: Projection = (p) => ({ x: p[0], y: -p[1] });

/** A view from the front: x to the right, z up the screen, y away; one millimetre is one pixel. */
const FROM_FRONT: Projection = (p) => ({ x: p[0], y: -p[2] });

const FRAME: ManipulatorFrame = { origin: [100, 100, 0], axes: WORLD_FRAME_AXES };

/** A view in which the z axis is seen at half the least length of an arrow. */
const SLANTED: Projection = (p) => ({ x: p[0], y: -p[1] + (p[2] * (MIN_AXIS_PX / 2)) / HANDLE_LENGTH_PX });

/** A pixel is a millimetre in these projections. */
const PIXEL = 1;

/** Expects two vectors to be equal within the precision of a float. */
function expectClose(a: Vec, b: Vec): void {
  a.forEach((value, i) => expect(value).toBeCloseTo(b[i] ?? Number.NaN));
}

describe('the handles', () => {
  it('are an arrow, a square, an arc and a box per axis, and the centre box', () => {
    const kinds = handles().map((handle) => handle.kind);
    expect(kinds.filter((kind) => kind === 'move')).toHaveLength(3);
    expect(kinds.filter((kind) => kind === 'plane')).toHaveLength(3);
    expect(kinds.filter((kind) => kind === 'turn')).toHaveLength(3);
    expect(kinds.filter((kind) => kind === 'scale')).toHaveLength(3);
    expect(kinds.filter((kind) => kind === 'scaleAll')).toHaveLength(1);
  });

  it('lie at the pivot as long as an arrow is on the screen: from above the arrows along x and y, and the squares and arcs between', () => {
    const shown = shownHandles(FROM_ABOVE, FRAME, PIXEL);
    const kinds = shown.map(({ handle }) => (handle.kind === 'move' ? `move${handle.axis}` : handle.kind));
    // z points at the viewer: its arrow is seen end on and has no handle, nor has anything in a plane with z.
    expect(kinds).toContain('move0');
    expect(kinds).toContain('move1');
    expect(kinds).not.toContain('move2');
    expect(shown.filter(({ handle }) => handle.kind === 'plane')).toHaveLength(1);
    expect(shown.filter(({ handle }) => handle.kind === 'turn')).toHaveLength(1);
    const arrow = shown.find(({ handle }) => handle.kind === 'move' && handle.axis === 0);
    expect(arrow?.at).toEqual({ x: 100 + HANDLE_LENGTH_PX, y: -100 });
  });

  it('leave out every handle behind the camera', () => {
    expect(shownHandles(() => null, FRAME, PIXEL)).toEqual([]);
  });

  it('leave out the handle of an axis seen shorter than the least a pointer can handle', () => {
    const kinds = shownHandles(SLANTED, FRAME, PIXEL).map(({ handle }) => handle.kind === 'move' && handle.axis);
    expect(kinds).not.toContain(2);
  });
});

describe('the handle under the pointer', () => {
  const shown = shownHandles(FROM_FRONT, FRAME, PIXEL);
  const origin: ScreenPoint = { x: 100, y: -0 };

  it('is the arrow near its shaft, whichever of the handles lies there', () => {
    const on = handleAt(shown, { x: origin.x + 80, y: 0 });
    expect(on).toEqual({ kind: 'move', axis: 0 });
    expect(handleAt(shown, { x: origin.x, y: -80 })).toEqual({ kind: 'move', axis: 2 });
  });

  it('is the centre box at the pivot, a scaling box on its axis, and the square in its plane', () => {
    expect(handleAt(shown, origin)).toEqual({ kind: 'scaleAll' });
    expect(handleAt(shown, { x: origin.x + 56, y: 0 })).toEqual({ kind: 'scale', axis: 0 });
    // The square between x and z (the plane whose normal is y) lies at 0.22 to 0.42 of an arrow.
    expect(handleAt(shown, { x: origin.x + 30, y: -30 })).toEqual({ kind: 'plane', axes: otherAxes(1) });
  });

  it('is none away from every handle, and on the arc it is the turn about the axis it belongs to', () => {
    expect(handleAt(shown, { x: origin.x + 200, y: 200 })).toBeNull();
    const on = (turn: number): ScreenPoint => ({
      x: origin.x + Math.cos(turn) * 0.82 * HANDLE_LENGTH_PX,
      y: -Math.sin(turn) * 0.82 * HANDLE_LENGTH_PX,
    });
    expect(handleAt(shown, on(Math.PI / 4))).toEqual({ kind: 'turn', axis: 1 });
  });
});

/** The centre box among some handles, moved aside. */
function box(shown: readonly ShownHandle[]): ShownHandle | undefined {
  return centreBoxAside(shown).find(({ handle }) => handle.kind === 'scaleAll');
}

describe('the centre box moved aside', () => {
  it('stands opposite to the arrows, and every other handle stays', () => {
    const at = { x: 10, y: 10 };
    const shown: readonly ShownHandle[] = [
      { handle: { kind: 'scaleAll' }, path: [at], at },
      { handle: { kind: 'move', axis: 0 }, path: [at, { x: 100, y: 10 }], at: { x: 100, y: 10 } },
    ];
    expect(box(shown)).toMatchObject({ at: { x: 10 - ASIDE_PX, y: 10 }, path: [{ x: 10 - ASIDE_PX, y: 10 }] });
    expect(centreBoxAside(shown)[1]).toBe(shown[1]);
  });

  it('stands below the centre where the arrows have no mean direction', () => {
    const at = { x: 0, y: 0 };
    expect(box([{ handle: { kind: 'scaleAll' }, path: [at], at }])?.at).toEqual({ x: 0, y: ASIDE_PX });
  });
});

describe('the handles on what is dragged at the centre', () => {
  it('are all of them with the centre box aside, or those that shift where nothing would turn or be scaled', () => {
    const shown = shownHandles(FROM_ABOVE, FRAME, PIXEL);
    expect(offeredHandles(FROM_ABOVE, FRAME, PIXEL, true)).toEqual(centreBoxAside(shown));
    const kinds = offeredHandles(FROM_ABOVE, FRAME, PIXEL, false).map(({ handle }) => handle.kind);
    expect(new Set(kinds)).toEqual(new Set(['move', 'plane']));
    expect(shifting(shown)).toHaveLength(kinds.length);
  });

  it('do not take the pointer near the centre, nor where the centre is not seen', () => {
    const shown = offeredHandles(FROM_ABOVE, FRAME, PIXEL, true);
    const [within, beyond] = [
      { x: 108, y: -100 },
      { x: 112, y: -100 },
    ] as const;
    expect(handleBesideCentre(FROM_ABOVE, FRAME, shown, within, 10)).toBeNull();
    expect(handleBesideCentre(FROM_ABOVE, FRAME, shown, beyond, 10)).toEqual({ kind: 'move', axis: 0 });
    expect(handleBesideCentre(() => null, FRAME, shown, beyond, 10)).toBeNull();
  });
});

describe('the same handle', () => {
  it('is of the same kind on the same axis or in the plane of the same axes; no handle is the same as none', () => {
    expect(sameHandle({ kind: 'move', axis: 0 }, { kind: 'move', axis: 0 })).toBe(true);
    expect(sameHandle({ kind: 'move', axis: 0 }, { kind: 'move', axis: 1 })).toBe(false);
    expect(sameHandle({ kind: 'move', axis: 0 }, { kind: 'turn', axis: 0 })).toBe(false);
    expect(sameHandle({ kind: 'plane', axes: [0, 1] }, { kind: 'plane', axes: [0, 1] })).toBe(true);
    expect(sameHandle({ kind: 'plane', axes: [0, 1] }, { kind: 'plane', axes: [1, 2] })).toBe(false);
    expect(sameHandle({ kind: 'scaleAll' }, { kind: 'scaleAll' })).toBe(true);
    expect(sameHandle(null, null)).toBe(false);
    expect(sameHandle({ kind: 'scaleAll' }, null)).toBe(false);
  });

  it('is every handle shown, each with itself only', () => {
    const shown = handles();
    shown.forEach((a, i) => shown.forEach((b, j) => expect(sameHandle(a, b)).toBe(i === j)));
  });
});

/** Matches a vector close to `expected`, each coordinate within the precision of a float. */
function near(expected: Vec) {
  return expected.map((value) => expect.closeTo(value));
}

describe('the shift of a drag', () => {
  const grab: ScreenPoint = { x: 150, y: -100 };
  const at: ScreenPoint = { x: 175, y: -90 };

  it('along an arrow is the travel along its axis, in a square the travel in its plane, in mm', () => {
    expect(shiftOf(FROM_ABOVE, FRAME, { kind: 'move', axis: 0 }, WORLD_FRAME_AXES, grab, at)).toEqual(near([25, 0, 0]));
    expect(shiftOf(FROM_ABOVE, FRAME, { kind: 'plane', axes: [0, 1] }, WORLD_FRAME_AXES, grab, at)).toEqual(
      near([25, -10, 0]),
    );
  });

  it('is carried by the directions given for the axes, as where the motion is read in another space', () => {
    const turned: readonly [Vec, Vec, Vec] = [
      [0, 1, 0],
      [-1, 0, 0],
      [0, 0, 1],
    ];
    expect(shiftOf(FROM_ABOVE, FRAME, { kind: 'move', axis: 0 }, turned, grab, at)).toEqual(near([0, 25, 0]));
  });

  it('in a square equals the two shifts along its arrows where its axes are at right angles (the special case against the general)', () => {
    const square = shiftOf(FROM_ABOVE, FRAME, { kind: 'plane', axes: [0, 1] }, WORLD_FRAME_AXES, grab, at);
    const alongX = shiftOf(FROM_ABOVE, FRAME, { kind: 'move', axis: 0 }, WORLD_FRAME_AXES, grab, at);
    const alongY = shiftOf(FROM_ABOVE, FRAME, { kind: 'move', axis: 1 }, WORLD_FRAME_AXES, grab, at);
    if (alongX === null || alongY === null) {
      throw new Error('the arrows along x and y are seen from above');
    }
    expect(square).toEqual(near([alongX[0], alongY[1], 0]));
  });

  it('is none for a handle that turns or scales, behind the camera, and in a square seen edge on', () => {
    for (const handle of [{ kind: 'turn', axis: 2 }, { kind: 'scale', axis: 0 }, { kind: 'scaleAll' }] as const) {
      expect(shiftOf(FROM_ABOVE, FRAME, handle, WORLD_FRAME_AXES, grab, at)).toBeNull();
    }
    expect(shiftOf(() => null, FRAME, { kind: 'move', axis: 0 }, WORLD_FRAME_AXES, grab, at)).toBeNull();
    expect(shiftOf(FROM_ABOVE, FRAME, { kind: 'plane', axes: [0, 2] }, WORLD_FRAME_AXES, grab, at)).toBeNull();
  });
});

describe('the amount of a drag', () => {
  it('along an axis is the travel of the pointer along it in mm, whatever its direction on the screen', () => {
    expect(moveAlong({ x: 1, y: 0 }, { x: 10, y: 10 }, { x: 35, y: 10 })).toBeCloseTo(25);
    // An axis that shows 2 pixels per mm and slanted: a travel of 10 pixels along it is 5 mm; across it, nothing.
    const slanted = { x: 1.2, y: 1.6 };
    expect(moveAlong(slanted, { x: 0, y: 0 }, { x: 6, y: 8 })).toBeCloseTo(5);
    expect(moveAlong(slanted, { x: 0, y: 0 }, { x: 1.6, y: -1.2 })).toBeCloseTo(0);
  });

  it('in a plane solves the pointer travel for the two axes, also where they are not at right angles on the screen', () => {
    const a = { x: 2, y: 0 };
    const b = { x: 1, y: 1 };
    const moved = moveInPlane(a, b, { x: 0, y: 0 }, { x: 7, y: 2 });
    // 7 = 2u + v and 2 = v: u = 2.5, v = 2.
    expect(moved?.[0]).toBeCloseTo(2.5);
    expect(moved?.[1]).toBeCloseTo(2);
  });

  it('in a plane seen edge on is none', () => {
    expect(moveInPlane({ x: 1, y: 0 }, { x: 2, y: 0 }, { x: 0, y: 0 }, { x: 5, y: 5 })).toBeNull();
    expect(moveInPlane({ x: 0, y: 0 }, { x: 1, y: 1 }, { x: 0, y: 0 }, { x: 5, y: 5 })).toBeNull();
  });

  it('in a plane equals two moves along the axes where the axes are at right angles (the special case against the general)', () => {
    const a = { x: 1.5, y: 0 };
    const b = { x: 0, y: -1.5 };
    const grab = { x: 3, y: 4 };
    const at = { x: 12, y: -2 };
    const both = moveInPlane(a, b, grab, at);
    expect(both?.[0]).toBeCloseTo(moveAlong(a, grab, at));
    expect(both?.[1]).toBeCloseTo(moveAlong(b, grab, at));
  });

  it('around the centre is the angle the pointer turns by, counter-clockwise as the eye sees it for an axis toward the viewer', () => {
    const centre = { x: 50, y: 50 };
    // From the right of the centre to above it is a quarter turn counter-clockwise on the screen (y points down).
    expect(turnAbout(centre, { x: 80, y: 50 }, { x: 50, y: 20 }, 1)).toBeCloseTo(Math.PI / 2);
    expect(turnAbout(centre, { x: 80, y: 50 }, { x: 50, y: 20 }, -1)).toBeCloseTo(-Math.PI / 2);
    expect(screenAngle(centre, { x: 50, y: 20 })).toBeCloseTo(Math.PI / 2);
  });

  it('turns the shorter way round, so that a drag through a half turn does not jump', () => {
    expect(turnBetween(3, -3)).toBeCloseTo(2 * Math.PI - 6);
    expect(turnBetween(-3, 3)).toBeCloseTo(6 - 2 * Math.PI);
    expect(turnBetween(0.5, 0.25)).toBeCloseTo(-0.25);
  });

  it('scaling along an axis is the ratio of the positions of the pointer along it from the centre', () => {
    const centre = { x: 0, y: 0 };
    const axis = { x: 0, y: -1 };
    expect(scaleAlong(axis, centre, { x: 0, y: -40 }, { x: 0, y: -60 })).toBeCloseTo(1.5);
    expect(scaleAlong(axis, centre, { x: 0, y: -40 }, { x: 25, y: -20 })).toBeCloseTo(0.5);
  });

  it('scaling is never below the least factor, and none where the pointer grabbed the centre', () => {
    const centre = { x: 0, y: 0 };
    expect(scaleAlong({ x: 1, y: 0 }, centre, { x: 40, y: 0 }, { x: -40, y: 0 })).toBe(MIN_SCALE);
    expect(scaleAlong({ x: 1, y: 0 }, centre, { x: MIN_GRAB_PX / 2, y: 0 }, { x: 40, y: 0 })).toBeNull();
    expect(scaleAbout(centre, { x: 0, y: MIN_GRAB_PX / 2 }, { x: 40, y: 0 })).toBeNull();
  });

  it('scaling every axis alike is the ratio of the distances from the centre, in every direction', () => {
    const centre = { x: 10, y: 10 };
    expect(scaleAbout(centre, { x: 10, y: 50 }, { x: 70, y: 10 })).toBeCloseTo(1.5);
    // Along an axis, the same drag gives the same factor where the pointer stays on the axis (the special case against the general).
    expect(scaleAlong({ x: 1, y: 0 }, centre, { x: 50, y: 10 }, { x: 70, y: 10 })).toBeCloseTo(
      scaleAbout(centre, { x: 50, y: 10 }, { x: 70, y: 10 }) ?? Number.NaN,
    );
  });
});

describe('the frame of the space', () => {
  it('View has the camera axes: to the right, up, and toward the viewer', () => {
    const identity = viewAxes([0, 0, 0, 1]);
    expect(identity).toEqual([
      [1, 0, 0],
      [0, 1, 0],
      [0, 0, 1],
    ]);
    // A quarter turn about the z axis takes right to up.
    const half = Math.SQRT1_2;
    const turned = viewAxes([0, 0, half, half]);
    expectClose(turned[0], [0, 1, 0]);
    expectClose(turned[1], [-1, 0, 0]);
    expectClose(turned[2], [0, 0, 1]);
  });

  it('is right-handed, so that the axis toward the viewer is the cross product of right and up', () => {
    const q: [number, number, number, number] = [0.3, -0.5, 0.2, Math.sqrt(1 - 0.09 - 0.25 - 0.04)];
    const [x, y, z] = viewAxes(q);
    const cross: Vec = [x[1] * y[2] - x[2] * y[1], x[2] * y[0] - x[0] * y[2], x[0] * y[1] - x[1] * y[0]];
    cross.forEach((value, i) => expect(value).toBeCloseTo(z[i] ?? Number.NaN));
  });

  it('has the axis that remains of two, and the screen length of a millimetre along an axis', () => {
    expect(remainingAxis([0, 2])).toBe(1);
    expect(remainingAxis([1, 2])).toBe(0);
    const axes: AxisIndex[] = [0, 1, 2];
    // Adding 0 turns the −0 of a flipped axis into 0.
    const seen = axes.map((axis) => screenPerMillimetre(FROM_FRONT, FRAME, axis));
    expect(seen.map((point) => [(point?.x ?? Number.NaN) + 0, (point?.y ?? Number.NaN) + 0])).toEqual([
      [1, 0],
      [0, 0],
      [0, -1],
    ]);
    expect(towardViewer([0, 0, 1], [0, 0, -1])).toBe(1);
    expect(towardViewer([0, 0, 1], [0, 0, 1])).toBe(-1);
  });
});
