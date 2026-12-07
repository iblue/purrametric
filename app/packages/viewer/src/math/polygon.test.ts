import { describe, expect, it } from 'vitest';

import { polygonAreaVector, polygonTriangleCount, triangulatePolygon } from './polygon';

/** The points of a polygon in the plane z = 0 as the packed array and the corner list 0 … n − 1. */
function planar(points: readonly (readonly [number, number])[]): { positions: Float32Array; corners: Uint32Array } {
  return {
    positions: Float32Array.from(points.flatMap(([x, y]) => [x, y, 0])),
    corners: Uint32Array.from(points.map((_, i) => i)),
  };
}

/** Twice the signed area (along +z) of the triangles `triangles` of the points of `positions`, summed. */
function areaOf(positions: Float32Array, triangles: Uint32Array): number {
  let area = 0;
  for (let t = 0; t < triangles.length; t += 3) {
    const [a, b, c] = [triangles[t] ?? 0, triangles[t + 1] ?? 0, triangles[t + 2] ?? 0];
    const [ax, ay] = [positions[a * 3] ?? 0, positions[a * 3 + 1] ?? 0];
    const [bx, by] = [positions[b * 3] ?? 0, positions[b * 3 + 1] ?? 0];
    const [cx, cy] = [positions[c * 3] ?? 0, positions[c * 3 + 1] ?? 0];
    area += (bx - ax) * (cy - ay) - (cx - ax) * (by - ay);
  }
  return area;
}

function triangulated(positions: Float32Array, corners: Uint32Array): Uint32Array {
  const out = new Uint32Array(3 * polygonTriangleCount(corners.length));
  triangulatePolygon(positions, corners, 0, corners.length, out, 0);
  return out;
}

describe('polygonTriangleCount', () => {
  it('cuts a polygon of n corners into n − 2 triangles', () => {
    expect([3, 4, 5, 8].map(polygonTriangleCount)).toEqual([1, 2, 3, 6]);
  });
});

describe('polygonAreaVector', () => {
  it('is twice the area along the normal that sees the corners counter-clockwise', () => {
    const { positions, corners } = planar([
      [0, 0],
      [2, 0],
      [2, 3],
      [0, 3],
    ]);
    expect(polygonAreaVector(positions, corners, 0, 4)).toEqual([0, 0, 12]);
    const reversed = Uint32Array.from([3, 2, 1, 0]);
    expect(polygonAreaVector(positions, reversed, 0, 4)).toEqual([0, 0, -12]);
  });
});

describe('triangulatePolygon', () => {
  it('keeps a triangle as it is', () => {
    const { positions, corners } = planar([
      [0, 0],
      [1, 0],
      [0, 1],
    ]);
    expect([...triangulated(positions, corners)]).toEqual([0, 1, 2]);
  });

  it('splits a convex quad along its shorter diagonal, whatever corner it starts at', () => {
    // The diagonal 1–3 is the shorter one: the quad is a kite long in x.
    const kite = [
      [-5, 0],
      [0, -1],
      [5, 0],
      [0, 1],
    ] as const;
    for (let start = 0; start < 4; start++) {
      const points = [...kite.slice(start), ...kite.slice(0, start)];
      const { positions, corners } = planar(points);
      const triangles = triangulated(positions, corners);
      // The short diagonal joins the two corners at y = ±1: it appears in both triangles.
      const shortEnds = points.flatMap(([, y], i) => (Math.abs(y) === 1 ? [i] : []));
      for (const end of shortEnds) {
        expect([...triangles].filter((corner) => corner === end).length).toBe(2);
      }
      expect(areaOf(positions, triangles)).toBeCloseTo(20, 9);
    }
  });

  it('covers a concave polygon exactly, every triangle turning as the polygon', () => {
    // An L-shaped hexagon of area 3.
    const { positions, corners } = planar([
      [0, 0],
      [2, 0],
      [2, 1],
      [1, 1],
      [1, 2],
      [0, 2],
    ]);
    const triangles = triangulated(positions, corners);
    expect(triangles.length).toBe(12);
    expect(areaOf(positions, triangles)).toBeCloseTo(6, 9);
    for (let t = 0; t < triangles.length; t += 3) {
      expect(areaOf(positions, triangles.slice(t, t + 3))).toBeGreaterThan(0);
    }
  });

  it('turns clockwise polygons clockwise', () => {
    const { positions, corners } = planar([
      [0, 0],
      [0, 1],
      [1, 1],
      [1, 0],
    ]);
    expect(areaOf(positions, triangulated(positions, corners))).toBeCloseTo(-2, 9);
  });

  it('writes the corners it is given, from the first of a longer list, into the place asked for', () => {
    const { positions } = planar([
      [0, 0],
      [1, 0],
      [1, 1],
      [0, 1],
    ]);
    const out = new Uint32Array(8).fill(99);
    triangulatePolygon(positions, Uint32Array.from([7, 3, 2, 1, 0, 8]), 1, 4, out, 2);
    expect([...out.subarray(0, 2)]).toEqual([99, 99]);
    expect([...out.subarray(8)]).toEqual([]);
    expect([...out.subarray(2)].every((corner) => corner < 4)).toBe(true);
  });

  it('still gives n − 2 triangles for a polygon without area or one folded onto itself', () => {
    const line = planar([
      [0, 0],
      [1, 0],
      [2, 0],
      [3, 0],
      [4, 0],
    ]);
    expect(triangulated(line.positions, line.corners).length).toBe(9);
    // A bow tie: its corners cross.
    const bow = planar([
      [0, 0],
      [2, 2],
      [2, 0],
      [0, 2],
    ]);
    expect(triangulated(bow.positions, bow.corners).length).toBe(6);
  });

  it('triangulates a polygon that is not planar by its mean plane', () => {
    // A saddle quad: its triangles cover the same corners twice (two triangles, four distinct corners).
    const positions = Float32Array.from([0, 0, 0, 1, 0, 1, 1, 1, 0, 0, 1, 1]);
    const out = triangulated(positions, Uint32Array.from([0, 1, 2, 3]));
    expect(new Set(out).size).toBe(4);
    expect(out.length).toBe(6);
  });
});
