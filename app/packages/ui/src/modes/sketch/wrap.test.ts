import type { LaidFaceView, NameId, Revived } from '@purrametric/protocol';
import type { Vec3 } from '@purrametric/viewer/api';
import { describe, expect, it } from 'vitest';

import { Wrapping } from './wrap';

/** The radius of the half cylinder the tests lay flat. */
const RADIUS = 10;

/** Its height along z. */
const HEIGHT = 5;

/**
 * A laid Face `face`: the part of the cylinder of radius [`RADIUS`] about z from the angle `from` to `to` in `steps`
 * strips of two triangles, up to [`HEIGHT`]; laid flat with x the length along the arc from the angle 0 (`mirrored`:
 * against it, which makes the triangles of the flat clockwise) and y the height.
 */
function cylinderFace(face: NameId, from: number, to: number, steps: number, mirrored = false): Revived<LaidFaceView> {
  const flat: number[] = [];
  const positions: number[] = [];
  for (let i = 0; i <= steps; i += 1) {
    const angle = from + ((to - from) * i) / steps;
    for (const z of [0, HEIGHT]) {
      flat.push((mirrored ? -1 : 1) * RADIUS * angle, z);
      positions.push(RADIUS * Math.cos(angle), RADIUS * Math.sin(angle), z);
    }
  }
  const triangles: number[] = [];
  for (let i = 0; i < steps; i += 1) {
    const [a, b, c, d] = [2 * i, 2 * i + 1, 2 * i + 2, 2 * i + 3];
    triangles.push(a, c, d, a, d, b);
  }
  return {
    face,
    flat: new Float32Array(flat),
    positions: new Float32Array(positions),
    normals: new Float32Array(positions.length),
    changes: new Float32Array(flat.length),
    sideNormals: new Float32Array(3 * triangles.length),
    triangles: new Uint32Array(triangles),
    outline: [],
  };
}

/** The Faces laid flat. */
function wrapping(...faces: Revived<LaidFaceView>[]): Wrapping {
  return Wrapping.of({ faces, joins: [], cuts: [] });
}

/** A half cylinder in 8 strips, one Face named 7. */
const HALF = wrapping(cylinderFace(7, 0, Math.PI, 8));

/** The angle of one strip of `HALF`. */
const STRIP = Math.PI / 8;

/**
 * The point of the mesh of `HALF` at the place `(x, y)` of the flat: on the chord of its strip, at the share of the arc
 * between the strip's sides, at height y.
 */
function onChord(x: number, y: number): Vec3 {
  const angle = x / RADIUS;
  const strip = Math.min(Math.floor(angle / STRIP), 7);
  const share = (angle - strip * STRIP) / STRIP;
  const [a0, a1] = [strip * STRIP, (strip + 1) * STRIP];
  return [
    RADIUS * (Math.cos(a0) + share * (Math.cos(a1) - Math.cos(a0))),
    RADIUS * (Math.sin(a0) + share * (Math.sin(a1) - Math.sin(a0))),
    y,
  ];
}

function expectNear(actual: readonly number[] | null | undefined, expected: readonly number[], digits = 4): void {
  expect(actual).not.toBeNull();
  expected.forEach((value, i) => expect(actual?.[i]).toBeCloseTo(value, digits));
}

describe('Wrapping.onFaces', () => {
  it('puts a point of the flat where its triangle has it on the Faces', () => {
    for (const [x, y] of [
      [3, 1],
      [12.5, 4.9],
      [RADIUS * Math.PI - 0.01, 2.5],
      [0, 0],
    ] as const) {
      const point = HALF.onFaces([x, y]);
      expect(point?.[2]).toBeCloseTo(y, 6);
      expectNear(point, onChord(x, y));
    }
  });

  it('puts nothing where no triangle lies: beyond the Faces on every side', () => {
    expect(HALF.onFaces([-0.5, 1])).toBeNull();
    expect(HALF.onFaces([RADIUS * Math.PI + 0.5, 1])).toBeNull();
    expect(HALF.onFaces([3, -0.5])).toBeNull();
    expect(HALF.onFaces([3, HEIGHT + 0.5])).toBeNull();
    expect(HALF.onFaces([-1e6, 1e6])).toBeNull();
  });

  it('reads clockwise triangles of a flat laid mirrored alike', () => {
    const mirrored = wrapping(cylinderFace(7, 0, Math.PI, 8, true));
    expectNear(mirrored.onFaces([-3, 1]), onChord(3, 1));
    expect(mirrored.onFaces([3, 1])).toBeNull();
  });

  it('finds nothing in a flat without Faces', () => {
    expect(wrapping().onFaces([0, 0])).toBeNull();
    expect(wrapping().runs([0, 0], [1, 1])).toEqual([]);
  });
});

describe('Wrapping.flatAt', () => {
  it('gives the place in the flat of a point on the Faces in its triangle, the inverse of onFaces', () => {
    const point = onChord(12.5, 3);
    // 12.5 lies in the strip 12.5 / (RADIUS · STRIP) = 3, whose triangles are 6 (lower) and 7.
    const lower = HALF.flatAt(7, 6, point);
    const upper = HALF.flatAt(7, 7, point);
    // The point lies in one of the two; read in the other, it lies on the plane of the strip all the same.
    expect(lower).not.toBeNull();
    expectNear(lower, [12.5, 3]);
    expectNear(upper, [12.5, 3]);
    expectNear(HALF.onFaces(lower ?? [0, 0]), point);
  });

  it('gives nothing for a Face the sketch does not lie on, or a triangle the Face does not have', () => {
    const point = onChord(3, 1);
    expect(HALF.flatAt(8, 0, point)).toBeNull();
    expect(HALF.flatAt(7, 16, point)).toBeNull();
    expect(HALF.flatAt(7, -1, point)).toBeNull();
  });

  it('counts the triangles of each Face from its own first', () => {
    const two = wrapping(cylinderFace(7, 0, Math.PI / 2, 4), cylinderFace(9, Math.PI / 2, Math.PI, 4));
    const point = onChord(RADIUS * (Math.PI / 2 + STRIP / 2), 1);
    // The fifth strip of the half cylinder is the first of Face 9: its triangles 0 and 1.
    expectNear(two.flatAt(9, 0, point), [RADIUS * (Math.PI / 2 + STRIP / 2), 1]);
    expect(two.flatAt(7, 8, point)).toBeNull();
  });
});

describe('Wrapping.runs', () => {
  it('follows a straight piece through every triangle it crosses, with a point at every side', () => {
    const runs = HALF.runs([1, 1], [30, 2]);
    expect(runs).toHaveLength(1);
    const run = runs[0] ?? [];
    expect(run[0]?.t).toBe(0);
    expect(run.at(-1)?.t).toBeCloseTo(1, 12);
    // From x = 1 in strip 0 to x = 30 in strip 7 (a strip is RADIUS · STRIP = 3.93 wide) the piece crosses the seven
    // sides between the strips and the diagonals of strips 1 to 7; in strip 0 it starts beyond the diagonal, which
    // runs from (0, 0) to (3.93, HEIGHT): two ends and fourteen crossings.
    expect(run).toHaveLength(16);
    for (const { t, point } of run) {
      const [x, y] = [1 + 29 * t, 1 + t];
      expectNear(point, onChord(x, y));
    }
    // In increasing order along the piece.
    expect(run.map((p) => p.t)).toEqual(run.map((p) => p.t).toSorted((a, b) => a - b));
  });

  it('starts where a piece enters the Faces and ends where it leaves them', () => {
    const runs = HALF.runs([-10, 1], [10, 1]);
    expect(runs).toHaveLength(1);
    expect(runs[0]?.[0]?.t).toBeCloseTo(0.5, 6);
    expectNear(runs[0]?.[0]?.point, [RADIUS, 0, 1]);
    expect(HALF.runs([-10, 1], [-5, 1])).toEqual([]);
    expect(HALF.runs([1, HEIGHT + 1], [30, HEIGHT + 1])).toEqual([]);
  });

  it('breaks where the piece leaves the Faces and goes on where it comes back', () => {
    // Two Faces with a gap of one strip between them, as around a hole.
    const apart = wrapping(cylinderFace(7, 0, 3 * STRIP, 3), cylinderFace(9, 4 * STRIP, 8 * STRIP, 4));
    const [from, to] = [RADIUS * STRIP, RADIUS * 6 * STRIP];
    const runs = apart.runs([from, 1], [to, 1]);
    expect(runs).toHaveLength(2);
    expect(runs[0]?.at(-1)?.t).toBeCloseTo(2 / 5, 6);
    expect(runs[1]?.[0]?.t).toBeCloseTo(3 / 5, 6);
  });

  it('runs on across a side two Faces share, as within one Face', () => {
    const joined = wrapping(cylinderFace(7, 0, Math.PI / 2, 4), cylinderFace(9, Math.PI / 2, Math.PI, 4));
    const runs = joined.runs([1, 1], [30, 2]);
    expect(runs).toHaveLength(1);
    expect(runs[0]?.map((p) => p.t)).toEqual(HALF.runs([1, 1], [30, 2])[0]?.map((p) => p.t));
  });

  it('gives a piece of no length as the one point it lies at, or nothing beyond the Faces', () => {
    const runs = HALF.runs([3, 1], [3, 1]);
    expect(runs).toHaveLength(1);
    expectNear(runs[0]?.[0]?.point, onChord(3, 1));
    expect(HALF.runs([-3, 1], [-3, 1])).toEqual([]);
  });

  it('follows a piece along a side of the triangles, which lies in both', () => {
    // The side between strips 1 and 2 runs up at x = 2 · RADIUS · STRIP.
    const x = 2 * RADIUS * STRIP;
    const runs = HALF.runs([x, 0.5], [x, 4.5]);
    expect(runs).toHaveLength(1);
    expectNear(runs[0]?.[0]?.point, onChord(x, 0.5));
    expectNear(runs[0]?.at(-1)?.point, onChord(x, 4.5));
  });
});

/**
 * The half cylinder `HALF` at a stage of Unwrap whose kernel lays the main turn into the plane z = 0 at its points of
 * the flat, and the turn 1 there shifted by `SHIFT` along x; it gives no turn −1.
 */
function stagedHalf(): Wrapping {
  const face = cylinderFace(7, 0, Math.PI, 8);
  const laidAt = (shift: number) =>
    new Float32Array(
      Array.from({ length: face.flat.length / 2 }, (_, i) => [
        (face.flat[2 * i] ?? 0) + shift,
        face.flat[2 * i + 1] ?? 0,
        0,
      ]).flat(),
    );
  const stage = {
    stage: 0.5,
    turns: [1],
    faces: [{ positions: laidAt(0), normals: face.normals, sideNormals: face.sideNormals, onTurns: [laidAt(SHIFT)] }],
  };
  return HALF.staged(stage);
}

/** How far the turn 1 of `stagedHalf` lies from its main turn. */
const SHIFT = 100;

describe('Wrapping on its turns', () => {
  it('lays every turn on the Faces as the main one where the sketch is wrapped', () => {
    for (const turn of [-2, 1, 5]) {
      expectNear(HALF.onFaces([3, 1], turn), onChord(3, 1));
      const [own, main] = [HALF.runs([1, 1], [30, 2], turn), HALF.runs([1, 1], [30, 2])];
      expect(own).toEqual(main);
    }
  });

  it('puts a point at a stage where the stage has its triangle on the turn, by the same triangle as in the flat', () => {
    const staged = stagedHalf();
    for (const [x, y] of [
      [3, 1],
      [12.5, 4.9],
    ] as const) {
      expectNear(staged.onFaces([x, y]), [x, y, 0]);
      expectNear(staged.onFaces([x, y], 1), [x + SHIFT, y, 0]);
    }
    // Where the flat has no triangle no turn has the point.
    expect(staged.onFaces([-0.5, 1], 1)).toBeNull();
  });

  it('puts nothing on a turn the stage does not give', () => {
    const staged = stagedHalf();
    expect(staged.onFaces([3, 1], -1)).toBeNull();
    expect(staged.runs([1, 1], [30, 2], -1)).toEqual([]);
  });

  it('follows a straight piece on a turn of the stage through the same triangles as on the main turn', () => {
    const staged = stagedHalf();
    const [main, turned] = [staged.runs([1, 1], [30, 2]), staged.runs([1, 1], [30, 2], 1)];
    expect(turned.map((run) => run.map(({ t }) => t))).toEqual(main.map((run) => run.map(({ t }) => t)));
    for (const run of turned) {
      for (const { t, point } of run) {
        expectNear(point, [1 + 29 * t + SHIFT, 1 + t, 0]);
      }
    }
  });

  it('finds the place in the flat on the main turn of the stage, and none on a Face the sketch does not lie on', () => {
    const staged = stagedHalf();
    expectNear(staged.flatAt(7, 0, [1, 0.5, 0]), [1, 0.5]);
    expect(staged.flatAt(8, 0, [1, 0.5, 0])).toBeNull();
  });
});
