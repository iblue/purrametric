import type { LaidFaceView, Revived, TurnView } from '@purrametric/protocol';
import type { SketchPosition } from '@purrametric/store';
import type { ScreenPoint, Vec3 } from '@purrametric/viewer/api';
import { describe, expect, it } from 'vitest';

import { MAIN_TURN } from './flat';
import { type FacesOnScreen, planeProjection, wrappedProjection } from './projection';
import { Wrapping } from './wrap';

/** The radius of the cylinder about z the tests wrap a sketch on. */
const RADIUS = 10;

/** The length of the flat once around the cylinder. */
const AROUND = 2 * Math.PI * RADIUS;

/** The height of the cylinder. */
const HEIGHT = 5;

/** The strips of its mesh. */
const STRIPS = 32;

/**
 * The cylinder laid flat as the main turn of a band: x the length along the arc from the angle 0 (from −AROUND / 2 to
 * AROUND / 2), y the height.
 */
function cylinder(): Revived<LaidFaceView> {
  const flat: number[] = [];
  const positions: number[] = [];
  for (let i = 0; i <= STRIPS; i += 1) {
    const angle = -Math.PI + (2 * Math.PI * i) / STRIPS;
    for (const z of [0, HEIGHT]) {
      flat.push(RADIUS * angle, z);
      positions.push(RADIUS * Math.cos(angle), RADIUS * Math.sin(angle), z);
    }
  }
  const triangles: number[] = [];
  for (let i = 0; i < STRIPS; i += 1) {
    const [a, b, c, d] = [2 * i, 2 * i + 1, 2 * i + 2, 2 * i + 3];
    triangles.push(a, c, d, a, d, b);
  }
  return {
    face: 7,
    flat: new Float32Array(flat),
    positions: new Float32Array(positions),
    normals: new Float32Array(positions.length),
    changes: new Float32Array(flat.length),
    sideNormals: new Float32Array(3 * triangles.length),
    triangles: new Uint32Array(triangles),
    outline: [],
  };
}

const WRAPPING = Wrapping.of({ faces: [cylinder()], joins: [], ends: [] });

/** The turn `k` of the band: the main turn moved k times once around. */
function turn(k: number): Revived<TurnView> {
  return { turn: k, motion: [1, 0, k * AROUND, 0], label: k === 0 ? null : [k * AROUND, 0], clip: null };
}

/** The turns shown: the main turn first, then one on each side. */
const TURNS = [turn(0), turn(-1), turn(1)];

/** The view looks down z: a point on the cylinder at its x and y; the half with y below zero lies behind. */
const LOOKING_DOWN: FacesOnScreen = {
  project: ([x, y]: Vec3) => ({ x, y }),
  occluded: ([, y]: Vec3) => y < -1e-9,
};

/** The view sees all of the cylinder. */
const SEEING_ALL: FacesOnScreen = { project: ([x, y]: Vec3) => ({ x, y }), occluded: () => false };

/** Where the point at the length `s` along the arc lies on the screen, on the chord of the mesh. */
function onChord(s: number): ScreenPoint {
  const angle = s / RADIUS;
  const step = (2 * Math.PI) / STRIPS;
  const strip = Math.floor((angle + Math.PI) / step);
  const a0 = -Math.PI + strip * step;
  const share = (angle - a0) / step;
  return {
    x: RADIUS * (Math.cos(a0) + share * (Math.cos(a0 + step) - Math.cos(a0))),
    y: RADIUS * (Math.sin(a0) + share * (Math.sin(a0 + step) - Math.sin(a0))),
  };
}

function expectAt(actual: ScreenPoint | null | undefined, expected: ScreenPoint): void {
  expect(actual?.x).toBeCloseTo(expected.x, 4);
  expect(actual?.y).toBeCloseTo(expected.y, 4);
}

/** The plane of the sketch on the screen: x to the right, y up. */
function project([x, y]: SketchPosition): ScreenPoint {
  return { x, y: -y };
}

describe('planeProjection', () => {
  it('draws in the plane by the frame, a copy on every turn shown, the main turn first', () => {
    const projection = planeProjection(project, TURNS);
    expect(projection.inPlane).toBe(true);
    expect(projection.point([1, 2, 0])).toEqual({ x: 1, y: -2 });
    expect(
      projection.path([
        [0, 0, 0],
        [3, 4, 0],
      ]),
    ).toEqual([
      { x: 0, y: -0 },
      { x: 3, y: -4 },
    ]);
    const copies = projection.copies([
      [
        [1, 1, 0],
        [2, 1, 0],
      ],
      [[5, 5, 0]],
    ]);
    expect(copies.map((copy) => copy.turn)).toEqual([0, -1, 1]);
    // Two polylines, broken between them.
    expect(copies[2]?.positions).toEqual([[1 + AROUND, 1, 0], [2 + AROUND, 1, 0], null, [5 + AROUND, 5, 0]]);
    expect(copies[2]?.screen[2]).toBeNull();
    expect(projection.pointCopies([1, 1, 0]).map((copy) => copy.position)).toEqual([
      [1, 1, 0],
      [1 - AROUND, 1, 0],
      [1 + AROUND, 1, 0],
    ]);
  });

  it('draws and finds a copy within the clip of its turn, and an offered point only on a turn shown', () => {
    const clipped: Revived<TurnView> = {
      ...turn(1),
      clip: [
        [0, 0],
        [10, 0],
        [10, 10],
        [0, 10],
      ],
    };
    const projection = planeProjection(project, [MAIN_TURN, clipped]);
    expect(projection.copies([[[1, 1, 0]]])[1]?.clip).toEqual([
      { x: 0, y: -0 },
      { x: 10, y: -0 },
      { x: 10, y: -10 },
      { x: 0, y: -10 },
    ]);
    expect(projection.offered([5, 5, 0], 1)).toEqual({ x: 5, y: -5 });
    expect(projection.offered([50, 5, 0], 1)).toBeNull();
    expect(projection.offered([5, 5, 0], 2)).toBeNull();
    expect(projection.offered([50, 5, 0], 0)).toEqual({ x: 50, y: -5 });
  });
});

describe('wrappedProjection', () => {
  it('draws a point where the laid mesh puts it on the Faces, on whichever turn it lies, and nothing off the Faces', () => {
    const projection = wrappedProjection(WRAPPING, TURNS, [0, 0, 0], SEEING_ALL);
    expect(projection.inPlane).toBe(false);
    expectAt(projection.point([3, 1, 0]), onChord(3));
    // A turn on, the same place on the Faces.
    expectAt(projection.point([3 + AROUND, 1, 0]), onChord(3));
    expectAt(projection.point([3 - AROUND, 1, 0]), onChord(3));
    expect(projection.point([3, HEIGHT + 1, 0])).toBeNull();
    // Beyond the turns shown.
    expect(projection.point([3 + 2 * AROUND, 1, 0])).toBeNull();
  });

  it('draws nothing the Faces hide', () => {
    const projection = wrappedProjection(WRAPPING, TURNS, [0, 0, 0], LOOKING_DOWN);
    expectAt(projection.point([RADIUS * (Math.PI / 2), 1, 0]), onChord(RADIUS * (Math.PI / 2)));
    expect(projection.point([-RADIUS * (Math.PI / 2), 1, 0])).toBeNull();
    const path = projection.path([
      [-RADIUS, 1, 0],
      [RADIUS, 1, 0],
    ]);
    // From the angle −1 to 1: the half below the x axis is hidden, the rest drawn.
    expect(path[0]).toBeNull();
    expectAt(path.at(-1), onChord(RADIUS));
  });

  it('runs a straight path through every triangle it crosses, on across the cut of the main turn', () => {
    const projection = wrappedProjection(WRAPPING, TURNS, [0, 0, 0], SEEING_ALL);
    // From 25 to 40 along the arc, across the cut at AROUND / 2 = 31.4 into the turn +1.
    const path = projection.path([
      [25, 1, 0],
      [40, 1, 0],
    ]);
    expect(path.every((at) => at !== null)).toBe(true);
    expectAt(path[0], onChord(25));
    expectAt(path.at(-1), onChord(40 - AROUND));
    // A point at each side of a strip it crosses: the strips are AROUND / STRIPS = 1.96 long.
    expect(path.length).toBeGreaterThan(2 * Math.floor(15 / (AROUND / STRIPS)));
  });

  it('breaks a path where it leaves the Faces', () => {
    const projection = wrappedProjection(WRAPPING, TURNS, [0, 0, 0], SEEING_ALL);
    const path = projection.path([
      [0, 1, 0],
      [0, HEIGHT + 2, 0],
      [4, HEIGHT + 2, 0],
      [4, 1, 0],
    ]);
    expect(path.filter((at) => at === null)).toHaveLength(1);
    expectAt(path[0], onChord(0));
    expectAt(path.at(-1), onChord(4));
  });

  it('lists every point of a curve as the copy whose place lies nearest the pointer', () => {
    // The pointer a turn on: the curve near the start of the main turn is found as its copy on the turn +1.
    const onward = wrappedProjection(WRAPPING, TURNS, [AROUND + 2, 1, 0], SEEING_ALL);
    const [copy] = onward.copies([
      [
        [1, 1, 0],
        [3, 1, 0],
      ],
    ]);
    expect(copy?.turn).toBe(1);
    expect(copy?.positions[0]?.[0]).toBeCloseTo(1 + AROUND, 4);
    expect(copy?.positions.at(-1)?.[0]).toBeCloseTo(3 + AROUND, 4);
    expectAt(copy?.screen[0], onChord(1));
  });

  it('lists the part of a curve more than half a turn from the pointer as the copy a turn back', () => {
    const projection = wrappedProjection(WRAPPING, TURNS, [0, 1, 0], SEEING_ALL);
    // From 0 to 50: up to AROUND / 2 = 31.4 it lies nearest the pointer itself, beyond that as its copy a turn back.
    const copies = projection.copies([
      [
        [0, 1, 0],
        [50, 1, 0],
      ],
    ]);
    expect(copies.map((copy) => copy.turn)).toEqual([0, -1]);
    const [near, back] = copies;
    const listed = near?.positions.flatMap((p) => (p === null ? [] : [p[0]])) ?? [];
    expect(listed.every((x) => x <= AROUND / 2 + 1e-6)).toBe(true);
    // The copy changes at the cut of the main turn, which lies half a turn from the pointer at 0.
    expect(back?.positions[0]?.[0]).toBeCloseTo(-AROUND / 2, 4);
    expect(back?.positions.at(-1)?.[0]).toBeCloseTo(50 - AROUND, 4);
    // The curve is drawn whole: the first copy runs on to where the second begins.
    expect(near?.screen.at(-1)).toEqual(back?.screen[0]);
  });

  it('lists a point once, as its copy nearest the pointer, and an offered copy only where it is that one', () => {
    const projection = wrappedProjection(WRAPPING, TURNS, [AROUND, 1, 0], SEEING_ALL);
    const copies = projection.pointCopies([2, 1, 0]);
    expect(copies).toHaveLength(1);
    expect(copies[0]?.turn).toBe(1);
    expect(copies[0]?.position[0]).toBeCloseTo(2 + AROUND, 4);
    expect(projection.pointCopies([2, HEIGHT + 1, 0])).toEqual([]);
    // The kernel offers the point on each turn shown; the pointer is a turn on.
    expect(projection.offered([2, 1, 0], 0)).toBeNull();
    expectAt(projection.offered([2 + AROUND, 1, 0], 1), onChord(2));
    expect(projection.offered([2 - AROUND, 1, 0], -1)).toBeNull();
  });

  it('keeps a turn to its clip', () => {
    // The turn +1 drawn only up to x = AROUND + 5: beyond, the flat does not reach.
    const clipped: Revived<TurnView> = {
      ...turn(1),
      clip: [
        [AROUND / 2, -10],
        [AROUND + 5, -10],
        [AROUND + 5, 10],
        [AROUND / 2, 10],
      ],
    };
    const projection = wrappedProjection(WRAPPING, [turn(0), clipped], [0, 0, 0], SEEING_ALL);
    expectAt(projection.point([AROUND + 2, 1, 0]), onChord(2));
    expect(projection.point([AROUND + 8, 1, 0])).toBeNull();
  });
});

/**
 * `WRAPPING` at a stage of Unwrap whose kernel puts every corner of the main turn at its place in the flat, in the plane
 * z = 0, and those of the turn 1 at theirs a turn on; it gives no turn −1.
 */
function stagedFlat(): Wrapping {
  const face = cylinder();
  const laidAt = (shift: number) =>
    new Float32Array(
      Array.from({ length: face.flat.length / 2 }, (_, i) => [
        (face.flat[2 * i] ?? 0) + shift,
        face.flat[2 * i + 1] ?? 0,
        0,
      ]).flat(),
    );
  return WRAPPING.staged({
    stage: 0.75,
    turns: [1],
    faces: [{ positions: laidAt(0), normals: face.normals, sideNormals: face.sideNormals, onTurns: [laidAt(AROUND)] }],
  });
}

describe('wrappedProjection while the Faces move', () => {
  it('draws a point on the turn it lies on where the stage puts that turn, and nothing on a turn it does not give', () => {
    const projection = wrappedProjection(stagedFlat(), TURNS, null, SEEING_ALL);
    expectAt(projection.point([3, 1, 0]), { x: 3, y: 1 });
    expectAt(projection.point([3 + AROUND, 1, 0]), { x: 3 + AROUND, y: 1 });
    expect(projection.point([3 - AROUND, 1, 0])).toBeNull();
  });

  it('lists every object as itself, on whichever turn it lies, wherever it lies', () => {
    const projection = wrappedProjection(stagedFlat(), TURNS, null, SEEING_ALL);
    // From 25 to 40, across the cut of the main turn at AROUND / 2 = 31.4 onto the turn 1.
    const copies = projection.copies([
      [
        [25, 1, 0],
        [40, 1, 0],
      ],
    ]);
    expect(copies).toHaveLength(1);
    const [copy] = copies;
    expect(copy?.turn).toBe(0);
    expect(copy?.positions[0]?.[0]).toBeCloseTo(25, 4);
    expect(copy?.positions.at(-1)?.[0]).toBeCloseTo(40, 4);
    // Drawn straight on through the cut, where the stage lays the turns side by side.
    for (const at of copy?.screen ?? []) {
      expect(at?.y).toBeCloseTo(1, 4);
    }
    expectAt(copy?.screen.at(-1), { x: 40, y: 1 });
    const [point] = projection.pointCopies([2 + AROUND, 1, 0]);
    expect(point?.turn).toBe(0);
    expect(point?.position[0]).toBeCloseTo(2 + AROUND, 4);
    // Every copy the kernel offers is drawn: each is itself.
    expectAt(projection.offered([2 + AROUND, 1, 0], 1), { x: 2 + AROUND, y: 1 });
    expectAt(projection.offered([2, 1, 0], 0), { x: 2, y: 1 });
  });

  it('before the first stage, lists an object as itself on the Faces it sets out from', () => {
    // Unwrap draws on the Faces as wrapped until the kernel gives a stage: the point on the turn 1 is itself there.
    const projection = wrappedProjection(WRAPPING, TURNS, null, SEEING_ALL);
    const [copy] = projection.pointCopies([2 + AROUND, 1, 0]);
    expect(copy?.turn).toBe(0);
    expectAt(copy?.screen, onChord(2));
  });
});
