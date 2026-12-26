import { describe, expect, it } from 'vitest';

import { linearOfPacked } from '../render/materials';
import { look } from '../testing/looks';

import { composeView, EMPTY_VIEW, type FaceMesh, type Revived, type ThreadView } from '@purrametric/protocol';

import type { Vec3 } from '../api';
import { element, ViewerBug } from '../bug';
import { EMPHASIS_HOVER, EMPHASIS_NONE, EMPHASIS_SELECTED } from '../emphasis';
import { SHEET_LOOK_ROW, SOLID_LOOK_ROW } from '../render/looks';
import {
  BASE_PLANES,
  basePlaneView,
  body,
  composedView,
  cube,
  modelView,
  modelViews,
  quadFace,
  squareSketch,
  straightEdgePiece,
  straightPiece,
} from '../testing/fixtures';
import { near } from '../testing/matchers';
import {
  basePlaneShape,
  constructionPlaneShape,
  EMPTY_PLANE_HALF_SIZE,
  MIN_PLANE_HALF_SIZE,
  planeCorners,
  placedPlaneHalfSize,
  planeHalfSize,
  PLANE_OBJECTS_SHARE,
  PLANE_REACH_SHARE,
} from './plane-shapes';
import {
  CORNER_NORMAL,
  CORNER_POSITION,
  CORNER_SIDE_0,
  CORNER_SIDE_FLOATS,
  CORNER_SIDE_SAG,
  CORNER_SLOT,
  CORNER_STRIDE,
  expandFaceCorners,
} from './face-corners';
import { Scene } from './scene';
import {
  BODY_NUMBERS,
  bodyNumber,
  assembleTriangleSides,
  assembleViewGeometry,
  type TriangleSides,
  SEGMENT_VERTICES,
  defaultLookRow,
  sameRows,
  SLOT_BODY_SHIFT,
  SLOT_FLAG_EMPHASIZED_ONLY,
  SLOT_FLAG_SHEET,
  SLOT_STATE_COMPONENTS,
  SLOT_STATE_FLAGS,
  SLOT_STATE_LOOK,
  SLOT_STATE_THREAD,
  SLOT_VERTEX_SLOT,
  SLOT_VERTEX_STRIDE,
  THREAD_RECORD_FLOATS,
} from './view-geometry';
import { ViewState } from './view-state';

const PRECISION = 6;

/** A quarter of a cylinder of radius 1 about z, from angle 0 to π/2, as one triangle with exact normals. */
function curvedTriangle(): Revived<FaceMesh> {
  const s = Math.SQRT1_2;
  // Corners at angle 0 (z = 0), π/2 (z = 0) and 0 (z = 1); side normals at the middles of the sides.
  return {
    face: 1,
    body: 2,
    planar: false,
    feature: null,
    positions: Float32Array.from([1, 0, 0, 0, 1, 0, 1, 0, 1]),
    normals: Float32Array.from([1, 0, 0, 0, 1, 0, 1, 0, 0]),
    sideNormals: Float32Array.from([s, s, 0, s, s, 0, 1, 0, 0]),
    triangles: Uint32Array.from([0, 1, 2]),
    edges: [],
    vertices: [],
  };
}

/** The shaders' quadratic normal at barycentric coordinates `b` of the first triangle of corner records. */
function quadraticNormal(records: Float32Array, b: Vec3): Vec3 {
  const at = (corner: number, offset: number, axis: number): number =>
    records[corner * CORNER_STRIDE + offset + axis] ?? Number.NaN;
  const n: number[] = [];
  for (let axis = 0; axis < 3; axis++) {
    const linear =
      b[0] * at(0, CORNER_NORMAL, axis) + b[1] * at(1, CORNER_NORMAL, axis) + b[2] * at(2, CORNER_NORMAL, axis);
    const side = (k: number): number => at(0, CORNER_SIDE_0 + k * CORNER_SIDE_FLOATS, axis);
    n.push(linear + 4 * (side(0) * b[0] * b[1] + side(1) * b[1] * b[2] + side(2) * b[2] * b[0]));
  }
  return [n[0] ?? 0, n[1] ?? 0, n[2] ?? 0];
}

describe('expandFaceCorners', () => {
  it('writes one record per triangle corner with position and normal', () => {
    const records = expandFaceCorners(curvedTriangle());
    expect(records).toHaveLength(3 * CORNER_STRIDE);
    expect(Array.from(records.subarray(CORNER_STRIDE + CORNER_POSITION, CORNER_STRIDE + CORNER_POSITION + 3))).toEqual([
      0, 1, 0,
    ]);
    expect(records[CORNER_SLOT]).toBe(0);
  });

  it('makes the quadratic normal meet the corner normals and the side normals', () => {
    const records = expandFaceCorners(curvedTriangle());
    expect(quadraticNormal(records, [1, 0, 0])).toEqual(near([1, 0, 0], PRECISION));
    expect(quadraticNormal(records, [0, 1, 0])).toEqual(near([0, 1, 0], PRECISION));
    const s = Math.SQRT1_2;
    expect(quadraticNormal(records, [0.5, 0.5, 0])).toEqual(near([s, s, 0], PRECISION));
    expect(quadraticNormal(records, [0, 0.5, 0.5])).toEqual(near([s, s, 0], PRECISION));
    expect(quadraticNormal(records, [0.5, 0, 0.5])).toEqual(near([1, 0, 0], PRECISION));
  });

  it('gives each side the sag of the surface above it, the same at every corner, and none to a straight side', () => {
    const records = expandFaceCorners(curvedTriangle());
    const sag = (corner: number, side: number): number =>
      records[corner * CORNER_STRIDE + CORNER_SIDE_0 + side * CORNER_SIDE_FLOATS + CORNER_SIDE_SAG] ?? Number.NaN;
    // A chord over a quarter of the unit circle, by the normals at its ends: sin²(45°) / 2.
    const quarter = Math.sin(Math.PI / 4) ** 2 / 2;
    for (let corner = 0; corner < 3; corner++) {
      expect(sag(corner, 0)).toBeCloseTo(quarter, PRECISION);
      expect(sag(corner, 1)).toBeCloseTo(quarter, PRECISION);
      // Along the axis of the cylinder the surface is straight.
      expect(sag(corner, 2)).toBe(0);
    }
  });

  it('estimates the sag of a short chord of a circle within a hundredth, signed by the side of the normals', () => {
    const angle = 0.2;
    const radius = 5;
    const end = [Math.cos(angle), Math.sin(angle)] as const;
    const middle = [Math.cos(angle / 2), Math.sin(angle / 2)] as const;
    // A chord from angle 0 to `angle` and a point above its start; the normals point out of the cylinder or into it.
    const mesh = (sign: number): Revived<FaceMesh> => ({
      ...curvedTriangle(),
      positions: Float32Array.from([radius, 0, 0, radius * end[0], radius * end[1], 0, radius, 0, 1]),
      normals: Float32Array.from([sign, 0, 0, sign * end[0], sign * end[1], 0, sign, 0, 0]),
      sideNormals: Float32Array.from([
        sign * middle[0],
        sign * middle[1],
        0,
        sign * middle[0],
        sign * middle[1],
        0,
        sign,
        0,
        0,
      ]),
    });
    const exact = radius * (1 - Math.cos(angle / 2));
    const outward = expandFaceCorners(mesh(1))[CORNER_SIDE_0 + CORNER_SIDE_SAG] ?? Number.NaN;
    expect(Math.abs(outward - exact)).toBeLessThan(exact / 100);
    // Seen from inside, the surface lies below the chord.
    expect(expandFaceCorners(mesh(-1))[CORNER_SIDE_0 + CORNER_SIDE_SAG]).toBeCloseTo(-outward, PRECISION);
  });

  it('gives a flat face no sag', () => {
    const flat = quadFace({ face: 1, body: 2, edges: [3, 4, 5, 6], vertices: [7, 8, 9, 10] }, [
      [0, 0, 0],
      [4, 0, 0],
      [4, 3, 0],
      [0, 3, 0],
    ]);
    const records = expandFaceCorners(flat);
    for (let corner = 0; corner < records.length / CORNER_STRIDE; corner++) {
      for (let side = 0; side < 3; side++) {
        expect(records[corner * CORNER_STRIDE + CORNER_SIDE_0 + side * CORNER_SIDE_FLOATS + CORNER_SIDE_SAG]).toBe(0);
      }
    }
  });

  it('rejects an inconsistent mesh', () => {
    const mesh = curvedTriangle();
    expect(() => expandFaceCorners({ ...mesh, sideNormals: new Float32Array(3) })).toThrow(ViewerBug);
    expect(() => expandFaceCorners({ ...mesh, triangles: Uint32Array.from([0, 1, 5]) })).toThrow(ViewerBug);
    expect(() => expandFaceCorners({ ...mesh, normals: new Float32Array(3) })).toThrow(ViewerBug);
  });
});

describe('ViewState', () => {
  const { body: box, faces } = cube([0, 0, 0], [10, 10, 10]);

  it('keeps the tree of a region a ray has built while the kernel sends the same region again', () => {
    const view = new ViewState();
    const down = { origin: [1, 0.5, 100] as const, direction: [0, 0, -1] as const };
    const show = (half: number, bodies = [box]) => {
      view.set(composedView({ bodies, faces, sketches: [squareSketch(100, 101, [], half, 20)] }));
      return view.regions.get(101);
    };
    expect(show(5)?.tree.built).toBe(false);
    expect(view.regions.get(101)?.tree.nearest(down, Infinity, () => true)?.t).toBe(80);
    const before = view.revision;
    // Another body: the view changes, the region arrives again with numbers of its own arrays.
    expect(show(5, [box, body(2, [])])?.tree.built).toBe(true);
    expect(view.revision).toBe(before + 1);
    expect(show(6)?.tree.built).toBe(false);
    expect(view.regions.get(101)?.bounds?.max).toEqual([6, 6, 20]);
    view.set(composedView({ bodies: [box], faces }));
    expect(view.regions.size).toBe(0);
  });

  it('keeps the entries of the faces whose meshes stay, and derives new ones for new meshes', () => {
    const view = new ViewState();
    const first = composedView({ bodies: [box], faces });
    view.set(first);
    expect(view.faces.size).toBe(6);
    expect(view.revision).toBe(1);
    const kept = view.faces.get(12);
    const moved = quadFace({ face: 10, body: 1, edges: [20, 21, 22, 23], vertices: [40, 42, 43, 41] }, [
      [0, 0, -1],
      [0, 10, -1],
      [10, 10, -1],
      [10, 0, -1],
    ]);
    view.set(composeView(first, modelView({ bodies: [box], faces: [moved], removedFaces: [11] })));
    expect(view.faces.size).toBe(5);
    expect(view.faces.get(10)?.bounds?.min[2]).toBe(-1);
    expect(view.faces.has(11)).toBe(false);
    expect(view.faces.get(12)).toBe(kept);
    expect(view.revision).toBe(2);
  });

  it('changes nothing when it gets the view it shows', () => {
    const view = new ViewState();
    const shown = composedView({ bodies: [box], faces });
    view.set(shown);
    const faceEntries = view.faces;
    view.set(shown);
    expect(view.revision).toBe(1);
    expect(view.faces).toBe(faceEntries);
  });

  it('changes nothing when it gets a view equal to the one it shows, though composed anew', () => {
    const view = new ViewState();
    const shown = composedView({ bodies: [box], faces });
    expect(view.set(shown)).toBe(true);
    const faceEntries = view.faces;
    const again = composeView(shown, modelView({ bodies: [body(1, [10, 11, 12, 13, 14, 15])] }));
    expect(again).not.toBe(shown);
    expect(view.set(again)).toBe(false);
    expect(view.revision).toBe(1);
    expect(view.faces).toBe(faceEntries);
    expect(view.set(composeView(shown, modelView({ bodies: [box], removedFaces: [10] })))).toBe(true);
    expect(view.revision).toBe(2);
  });

  it('stays unchanged when a face of the view is inconsistent', () => {
    const view = new ViewState();
    view.set(composedView({ bodies: [box], faces }));
    const broken = { ...curvedTriangle(), face: 99, sideNormals: new Float32Array(1) };
    expect(() => {
      view.set(composedView({ faces: [broken] }));
    }).toThrow(ViewerBug);
    expect(view.faces.size).toBe(6);
    expect(view.revision).toBe(1);
  });
});

/** An M6 thread of feature 90 on two holes: the first on faces 10 and 11 of the cube, the second on face 12. */
function thread(extent: ThreadView['thread']['extent']): Revived<ThreadView> {
  return {
    feature: 90,
    thread: { majorDiameter: 6, pitch: 1, extent, designation: null },
    faces: [10, 11, 12],
    holes: [
      { start: [1, 2, 10], direction: [0, 0, -1], radial: [1, 0, 0], faces: [10, 11] },
      { start: [5, 5, 10], direction: [0, 0, -1], radial: [0, 1, 0], faces: [12, 11] },
    ],
  };
}

describe('assembleViewGeometry', () => {
  const { body: box, faces } = cube([0, 0, 0], [10, 10, 10]);

  it('numbers faces, then edges, then regions, then sketch curves, and writes the slots into the vertex data', () => {
    const view = new ViewState();
    view.set(composedView({ bodies: [box], faces, sketches: [squareSketch(100, 101, [102, 103, 104, 105], 5, 20)] }));
    const geometry = assembleViewGeometry(view);
    expect(geometry.cornerCount).toBe(6 * 2 * 3);
    expect(geometry.faces.map((f) => f.name)).toEqual([10, 11, 12, 13, 14, 15]);
    // The six records of the second face carry its slot.
    expect(geometry.corners[6 * CORNER_STRIDE + CORNER_SLOT]).toBe(1);
    expect(geometry.slots.count).toBe(6 + 12 + 1 + 4);
    expect(geometry.regionVertexCount).toBe(6);
    expect(geometry.regionVertices[SLOT_VERTEX_SLOT]).toBe(18);
    expect(geometry.curves.map((c) => c.name)).toEqual([102, 103, 104, 105]);
    // Each side of the square is one segment, with the slot of its curve at both ends.
    expect(geometry.curveSegmentCount).toBe(4);
    expect(geometry.curveSegments).toHaveLength(4 * SEGMENT_VERTICES * SLOT_VERTEX_STRIDE);
    expect(geometry.curveSegments[SLOT_VERTEX_SLOT]).toBe(19);
    expect(
      geometry.curveSegments[3 * SEGMENT_VERTICES * SLOT_VERTEX_STRIDE + SLOT_VERTEX_STRIDE + SLOT_VERTEX_SLOT],
    ).toBe(22);
    expect(geometry.bounds).toEqual({ min: [-5, -5, 0], max: [10, 10, 20] });
    expect(geometry.faceBounds).toEqual({ min: [0, 0, 0], max: [10, 10, 10] });
  });

  it('draws a construction curve after the sketch curves, picks it apart, and holds it in names and bounds', () => {
    const helix = {
      name: 300,
      polyline: Float32Array.from([0, 0, 0, 20, 0, 15, 0, 0, 30]),
      middle: [20, 0, 15] as Vec3,
      points: [],
    };
    const view = new ViewState();
    view.set(
      composedView({
        bodies: [box],
        faces,
        sketches: [squareSketch(100, 101, [102, 103, 104, 105], 5, 20)],
        curves: [helix],
      }),
    );
    expect(view.names.has(300)).toBe(true);
    const geometry = assembleViewGeometry(view);
    expect(geometry.curves.map((c) => c.name)).toEqual([102, 103, 104, 105]);
    expect(geometry.constructionCurves).toEqual([{ name: 300, points: helix.polyline }]);
    // Its two segments follow the four of the sketch, with the slot after those of the sketch curves.
    expect(geometry.slots.count).toBe(6 + 12 + 1 + 4 + 1);
    expect(geometry.curveSegmentCount).toBe(4 + 2);
    const first = 4 * SEGMENT_VERTICES * SLOT_VERTEX_STRIDE;
    expect(geometry.curveSegments[first + SLOT_VERTEX_SLOT]).toBe(23);
    expect(geometry.curveSegments[first + 3 * SLOT_VERTEX_STRIDE + SLOT_VERTEX_SLOT]).toBe(23);
    expect(geometry.bounds).toEqual({ min: [-5, -5, 0], max: [20, 10, 30] });
    // Selected by its name, it is all that is assembled.
    const selected = assembleViewGeometry(view, new Set([300]));
    expect(selected.constructionCurves.map((c) => c.name)).toEqual([300]);
    expect(selected.curveSegmentCount).toBe(2);
    expect(selected.bounds).toEqual({ min: [0, 0, 0], max: [20, 0, 30] });
    expect(assembleViewGeometry(view, new Set([10])).constructionCurves).toEqual([]);
  });

  it('numbers the bodies from 1 in the order of the view, anew after the last number', () => {
    expect(bodyNumber(0)).toBe(1);
    expect(bodyNumber(BODY_NUMBERS - 1)).toBe(BODY_NUMBERS);
    expect(bodyNumber(BODY_NUMBERS)).toBe(1);
    // Above the flag of a sheet, the largest number still fits the sixteen bits of a state.
    expect((BODY_NUMBERS << SLOT_BODY_SHIFT) | SLOT_FLAG_SHEET).toBeLessThan(2 ** 16);
  });

  it('counts the bodies of the faces it shows', () => {
    const sheet = quadFace({ face: 50, body: 5, edges: [51, 52, 53, 54], vertices: [55, 56, 57, 58] }, [
      [0, 0, 0],
      [1, 0, 0],
      [1, 1, 0],
      [0, 1, 0],
    ]);
    const view = new ViewState();
    view.set(composedView({ bodies: [box], faces }));
    expect(assembleViewGeometry(view).faceBodies).toBe(1);
    view.set(composedView({ bodies: [box, body(5, [50], false)], faces: [...faces, sheet] }));
    expect(assembleViewGeometry(view).faceBodies).toBe(2);
    // Of the faces selected, only those of the cube are shown.
    expect(assembleViewGeometry(view, new Set([10, 11])).faceBodies).toBe(1);
  });

  it('takes each edge and vertex once, though both faces at it send it', () => {
    const view = new ViewState();
    view.set(composedView({ bodies: [box], faces }));
    const geometry = assembleViewGeometry(view);
    expect(geometry.edges).toHaveLength(12);
    expect(new Set(geometry.edges.map((e) => e.name)).size).toBe(12);
    expect(geometry.vertices).toHaveLength(8);
    // Each edge has one segment.
    expect(geometry.edgeSegmentCount).toBe(12);
    expect(geometry.edgeSegments).toHaveLength(12 * SEGMENT_VERTICES * SLOT_VERTEX_STRIDE);
    expect(geometry.edgeSegments[SLOT_VERTEX_SLOT]).toBe(6);
  });

  it('gives solids and sheets their default looks, flags sheets and writes the emphasis of each slot', () => {
    const sheet = quadFace({ face: 50, body: 5, edges: [51, 52, 53, 54], vertices: [55, 56, 57, 58] }, [
      [0, 0, 0],
      [1, 0, 0],
      [1, 1, 0],
      [0, 1, 0],
    ]);
    const view = new ViewState();
    view.set(composedView({ bodies: [box, body(5, [50], false)], faces: [...faces, sheet] }));
    const geometry = assembleViewGeometry(view);
    const states = new Uint16Array(geometry.slots.count * SLOT_STATE_COMPONENTS);
    const rows = geometry.slots.lookRows(defaultLookRow);
    geometry.slots.writeStates(
      states,
      (name) => (name === 50 ? EMPHASIS_HOVER : name === 20 ? EMPHASIS_SELECTED : EMPHASIS_NONE),
      rows,
    );
    expect(states[SLOT_STATE_LOOK]).toBe(SOLID_LOOK_ROW);
    // The faces of the first body carry its number above the flags, those of the sheet its number and the flag.
    expect(states[SLOT_STATE_FLAGS]).toBe(bodyNumber(0) << SLOT_BODY_SHIFT);
    expect(states[6 * SLOT_STATE_COMPONENTS]).toBe(EMPHASIS_HOVER);
    expect(states[6 * SLOT_STATE_COMPONENTS + SLOT_STATE_LOOK]).toBe(SHEET_LOOK_ROW);
    expect(states[6 * SLOT_STATE_COMPONENTS + SLOT_STATE_FLAGS]).toBe(
      (bodyNumber(1) << SLOT_BODY_SHIFT) | SLOT_FLAG_SHEET,
    );
    // An edge belongs to no body.
    expect(states[7 * SLOT_STATE_COMPONENTS]).toBe(EMPHASIS_SELECTED);
    expect(states[7 * SLOT_STATE_COMPONENTS + SLOT_STATE_FLAGS]).toBe(0);
    expect(geometry.faceBodies).toBe(2);
    expect(() => {
      geometry.slots.writeStates(new Uint16Array(1), () => EMPHASIS_NONE, rows);
    }).toThrow(ViewerBug);
    expect(() => {
      geometry.slots.writeStates(states, () => EMPHASIS_NONE, new Uint16Array(1));
    }).toThrow(ViewerBug);
  });

  it('draws the pieces of edges with the edges, only while emphasized, and picks them with the edges without pieces', () => {
    const cut = cube([-10, -10, 0], [10, 10, 20]);
    const halves = [
      straightEdgePiece(120, 26, [-10, 10, 20], [0, 10, 20]),
      straightEdgePiece(121, 26, [0, 10, 20], [10, 10, 20]),
    ];
    const view = new ViewState();
    view.set(composedView({ bodies: [cut.body], faces: cut.faces, edgePieces: halves }));
    expect(view.names.has(120) && view.names.has(121)).toBe(true);
    const geometry = assembleViewGeometry(view);
    // The six faces, the twelve edges, then the two pieces, drawn as edges.
    expect(geometry.slots.count).toBe(20);
    expect(geometry.edgeSegmentCount).toBe(14);
    const states = new Uint16Array(geometry.slots.count * SLOT_STATE_COMPONENTS);
    geometry.slots.writeStates(states, () => EMPHASIS_NONE, geometry.slots.lookRows(defaultLookRow));
    const flags = (slot: number) =>
      (states[slot * SLOT_STATE_COMPONENTS + SLOT_STATE_FLAGS] ?? 0) & ((1 << SLOT_BODY_SHIFT) - 1);
    expect(Array.from({ length: 18 }, (_, slot) => flags(slot))).toEqual(Array.from({ length: 18 }, () => 0));
    expect([18, 19].map(flags)).toEqual([SLOT_FLAG_EMPHASIZED_ONLY, SLOT_FLAG_EMPHASIZED_ONLY]);
    // Picked where pieces of edges are taken: the edges without pieces as their own only piece, and the pieces.
    const picks = geometry.edgePieces.map((p) => `${p.kind} ${p.name}`);
    expect(picks).toHaveLength(13);
    expect(picks).toContain('edgePiece 120');
    expect(picks).toContain('edgePiece 121');
    expect(picks).not.toContain('edge 26');
    // A selected piece is assembled alone, as an overlay draws it.
    const selected = assembleViewGeometry(view, new Set([121]));
    expect(selected.edgePieces.map((p) => p.name)).toEqual([121]);
    expect(selected.edgeSegmentCount).toBe(1);
  });

  it('draws the pieces of sketch curves last, only while emphasized, and picks them with the curves without pieces', () => {
    const square = squareSketch(100, 101, [102, 103, 104, 105], 5, 0);
    const halves = [straightPiece(110, 102, [-5, -5, 0], [0, -5, 0]), straightPiece(111, 102, [0, -5, 0], [5, -5, 0])];
    const view = new ViewState();
    view.set(composedView({ sketches: [{ ...square, pieces: halves }] }));
    expect(view.names.has(110) && view.names.has(111)).toBe(true);
    const geometry = assembleViewGeometry(view);
    // The region, the four sides, then the two pieces.
    expect(geometry.slots.count).toBe(7);
    expect(geometry.curveSegmentCount).toBe(6);
    const states = new Uint16Array(geometry.slots.count * SLOT_STATE_COMPONENTS);
    geometry.slots.writeStates(states, () => EMPHASIS_NONE, geometry.slots.lookRows(defaultLookRow));
    const flags = (slot: number) => states[slot * SLOT_STATE_COMPONENTS + SLOT_STATE_FLAGS];
    expect([0, 1, 2, 3, 4].map(flags)).toEqual([0, 0, 0, 0, 0]);
    expect([5, 6].map(flags)).toEqual([SLOT_FLAG_EMPHASIZED_ONLY, SLOT_FLAG_EMPHASIZED_ONLY]);
    // Picked where pieces are taken: the pieces, and the sides without pieces as their own only piece.
    expect(geometry.pieces.map((p) => `${p.kind} ${p.name}`)).toEqual([
      'sketchCurve 103',
      'sketchCurve 104',
      'sketchCurve 105',
      'sketchPiece 110',
      'sketchPiece 111',
    ]);
    // A selected piece is assembled alone, as an overlay draws it.
    const selected = assembleViewGeometry(view, new Set([111]));
    expect(selected.pieces.map((p) => p.name)).toEqual([111]);
    expect(selected.curveSegmentCount).toBe(1);
  });

  it('takes the rows of the looks of the faces from the given function, and the solid default for the rest', () => {
    const view = new ViewState();
    view.set(composedView({ bodies: [box], faces }));
    const geometry = assembleViewGeometry(view);
    const seen: [number, boolean][] = [];
    const rows = geometry.slots.lookRows((name, sheet) => {
      seen.push([name, sheet]);
      return name;
    });
    expect(seen).toEqual(faces.map((face) => [face.face, false]));
    expect(Array.from(rows.slice(0, 6))).toEqual(faces.map((face) => face.face));
    expect(Array.from(rows.slice(6)).every((row) => row === SOLID_LOOK_ROW)).toBe(true);
  });

  it('puts the holes of the threads into the table and their numbers into the states of their faces', () => {
    const view = new ViewState();
    view.set(composedView({ bodies: [box], faces, threads: [thread({ type: 'depth', depth: 4 })] }));
    const geometry = assembleViewGeometry(view);
    expect(geometry.threadHoleCount).toBe(2);
    expect([...geometry.threadHoles]).toEqual([
      1, 2, 10, 1, 0, 0, -1, 4, 1, 0, 0, 1, 5, 5, 10, 1, 0, 0, -1, 4, 0, 1, 0, 1,
    ]);
    expect(geometry.threadHoles).toHaveLength(2 * THREAD_RECORD_FLOATS);
    const states = new Uint16Array(geometry.slots.count * SLOT_STATE_COMPONENTS);
    geometry.slots.writeStates(states, () => EMPHASIS_NONE, geometry.slots.lookRows(defaultLookRow));
    // The number of the hole: face 11 of both holes takes the first.
    const hole = (slot: number) => element(states, slot * SLOT_STATE_COMPONENTS + SLOT_STATE_THREAD);
    expect([0, 1, 2, 3].map(hole)).toEqual([1, 1, 2, 0]);
    // The edges after the faces carry none.
    expect(hole(6)).toBe(0);
  });

  it('marks a thread that runs over its faces as without a depth', () => {
    const view = new ViewState();
    view.set(composedView({ bodies: [box], faces, threads: [thread({ type: 'full' })] }));
    const geometry = assembleViewGeometry(view);
    expect(geometry.threadHoles[7]).toBe(0);
    expect(geometry.threadHoles[THREAD_RECORD_FLOATS - 1]).toBe(0);
  });

  it('rejects a face of a body the view does not list', () => {
    const view = new ViewState();
    view.set(composedView({ bodies: [], faces }));
    expect(() => assembleViewGeometry(view)).toThrow(ViewerBug);
  });

  it('assembles an empty view', () => {
    const geometry = assembleViewGeometry(new ViewState());
    expect(geometry.cornerCount).toBe(0);
    expect(geometry.threadHoleCount).toBe(0);
    expect(geometry.slots.count).toBe(0);
    expect(geometry.bounds).toBeNull();
  });
});

/** A side as text: the slot of its face and its two ends, `x,y,z` each, in either order. */
function sideKey(slot: number, ends: readonly (readonly number[])[]): string {
  return `${slot}:${ends
    .map((end) => end.join())
    .toSorted()
    .join('|')}`;
}

/** The sides written as segments, as `sideKey`s; both ends of a segment carry the slot of its face. */
function writtenSides(sides: TriangleSides): string[] {
  return Array.from({ length: sides.count }, (_, i) => {
    const at = (end: number) => (i * SEGMENT_VERTICES + end) * SLOT_VERTEX_STRIDE;
    const point = (end: number) => Array.from(sides.segments.subarray(at(end), at(end) + 3));
    const slot = sides.segments[at(0) + SLOT_VERTEX_SLOT] ?? Number.NaN;
    expect(sides.segments[at(1) + SLOT_VERTEX_SLOT]).toBe(slot);
    return sideKey(slot, [point(0), point(1)]);
  });
}

describe('assembleTriangleSides', () => {
  const { body: box, faces } = cube([0, 0, 0], [10, 10, 10]);

  it('writes each side of the triangles of a face once, the shared ones too, with the slot of its face', () => {
    const view = new ViewState();
    view.set(composedView({ bodies: [box], faces }));
    const geometry = assembleViewGeometry(view);
    const sides = assembleTriangleSides(geometry);
    // Two triangles per square: its four sides and the diagonal they share.
    expect(sides.count).toBe(6 * 5);
    expect(sides.segments).toHaveLength(6 * 5 * SEGMENT_VERTICES * SLOT_VERTEX_STRIDE);
    // The special case (each side once) against the general one (every side of every triangle, then the distinct).
    const every = new Set<string>();
    geometry.faces.forEach((face, slot) => {
      const point = (index: number) => Array.from({ length: 3 }, (_, axis) => face.positions[index * 3 + axis] ?? 0);
      for (let t = 0; t < face.triangles.length; t += 3) {
        for (const [from, to] of [
          [0, 1],
          [1, 2],
          [2, 0],
        ] as const) {
          every.add(sideKey(slot, [point(face.triangles[t + from] ?? 0), point(face.triangles[t + to] ?? 0)]));
        }
      }
    });
    const written = writtenSides(sides);
    expect(written).toHaveLength(every.size);
    expect(new Set(written)).toEqual(every);
  });

  it('writes nothing for a view without faces', () => {
    const sides = assembleTriangleSides(assembleViewGeometry(new ViewState()));
    expect(sides.count).toBe(0);
    expect(sides.segments).toHaveLength(0);
  });

  it('is assembled for the active geometry once, and anew when the view changes', () => {
    const scene = new Scene();
    const main = composedView({ bodies: [box], faces });
    scene.setModelViews(modelViews({ Main: main }));
    const first = scene.activeTriangleSides();
    expect(first.count).toBe(6 * 5);
    expect(scene.activeTriangleSides()).toBe(first);
    scene.setModelViews(modelViews({ Main: composeView(main, modelView({ bodies: [box], removedFaces: [10] })) }));
    expect(scene.activeTriangleSides().count).toBe(5 * 5);
  });
});

describe('planes', () => {
  it('are sized to the model, within limits', () => {
    expect(planeHalfSize(null)).toBe(EMPTY_PLANE_HALF_SIZE);
    expect(planeHalfSize({ min: [0, 0, 0], max: [1, 1, 1] })).toBe(MIN_PLANE_HALF_SIZE);
    expect(planeHalfSize({ min: [-200, 0, 0], max: [10, 10, 10] })).toBeCloseTo(200 * PLANE_REACH_SHARE);
  });

  it('are squares in their planes', () => {
    const corners = planeCorners(basePlaneShape(basePlaneView('Front'), 10));
    expect(corners.map((c) => c[1])).toEqual([0, 0, 0, 0]);
    expect(corners[0]).toEqual([-10, 0, -10]);
    expect(corners[2]).toEqual([10, 0, 10]);
  });

  it('draw a construction plane as a base plane of its frame, around its origin', () => {
    const frame = { origin: [0, -7, 0], x: [1, 0, 0], y: [0, 0, 1], z: [0, -1, 0] } as const;
    const shape = constructionPlaneShape({ name: 70, frame }, 10);
    expect(shape.owner).toEqual({ kind: 'plane', name: 70 });
    const base = planeCorners(basePlaneShape(basePlaneView('Front'), 10));
    expect(planeCorners(shape)).toEqual(base.map(([x, y, z]) => [x, y - 7, z]));
  });

  it('draw a construction plane around its objects, large enough to hold them, sized to the model where it lies', () => {
    const frame = { origin: [0, -7, 0], x: [1, 0, 0], y: [0, 0, 1], z: [0, -1, 0] } as const;
    const far = { min: [1000, 0, 0], max: [1200, 0, 150] } as const;
    const at = (reach: number) => ({ name: 70, frame, place: { centre: [1100, -7, 75] as const, reach } });
    const small = constructionPlaneShape(at(0), 10, far);
    // The model reaches 125 from its middle, not 1200 from the origin.
    expect(small.halfSize).toBeCloseTo(125 * PLANE_REACH_SHARE);
    expect(small.frame).toEqual({ ...frame, origin: [1100, -7, 75] });
    const h = small.halfSize;
    expect(planeCorners(small)[0]).toEqual([1100 - h, -7, 75 - h]);
    expect(constructionPlaneShape(at(500), 10, far).halfSize).toBeCloseTo(500 * PLANE_OBJECTS_SHARE);
    expect(placedPlaneHalfSize({ min: [0, 0, 0], max: [1, 1, 1] }, 0)).toBe(MIN_PLANE_HALF_SIZE);
    expect(placedPlaneHalfSize(null, 0)).toBe(EMPTY_PLANE_HALF_SIZE);
  });
});

describe('Scene', () => {
  const { body: box, faces } = cube([0, 0, 0], [10, 10, 10]);

  it('assembles a view only when it changed', () => {
    const scene = new Scene();
    const main = composedView({ bodies: [box], faces });
    scene.setModelViews(modelViews({ Main: main }));
    const first = scene.activeGeometry();
    expect(scene.activeGeometry()).toBe(first);
    scene.setModelViews(modelViews({ Main: main }));
    expect(scene.activeGeometry()).toBe(first);
    scene.setModelViews(modelViews({ Main: composeView(main, modelView({ bodies: [box], removedFaces: [10] })) }));
    expect(scene.activeGeometry()).not.toBe(first);
    expect(scene.activeGeometry().faces).toHaveLength(5);
  });

  it('shows faces in their looks, the previewed ones over the set ones, and the others in the defaults', () => {
    const scene = new Scene();
    const gold = look('gold');
    const red = look('plasticGlossy', { color: linearOfPacked(0xff0000) });
    const revision = scene.lookRevision;
    scene.setModelViews(modelViews({ Main: { ...EMPTY_VIEW, looks: new Map([[10, gold]]) } }));
    expect(scene.lookRevision).toBeGreaterThan(revision);
    expect(scene.lookOf(10)).toBe(gold);
    expect(scene.lookOf(11)).toBeUndefined();
    const table = scene.lookTable();
    expect(scene.lookTable()).toBe(table);
    expect(scene.lookRowOf(10, false)).toBe(table.rowOf(gold));
    expect(scene.lookRowOf(11, false)).toBe(SOLID_LOOK_ROW);
    expect(scene.lookRowOf(11, true)).toBe(SHEET_LOOK_ROW);
    scene.previewLooks(new Map([[10, red]]));
    expect(scene.lookOf(10)).toBe(red);
    expect(scene.lookTable()).not.toBe(table);
    expect(scene.lookRowOf(10, false)).toBe(scene.lookTable().rowOf(red));
    scene.previewLooks(null);
    expect(scene.lookOf(10)).toBe(gold);
    // The same looks again change nothing; the main view's look counts over another view's.
    const main = { ...EMPTY_VIEW, looks: new Map([[10, gold]]) };
    scene.setModelViews(modelViews({ Main: main }));
    const unchanged = scene.lookRevision;
    scene.setModelViews(modelViews({ Main: main }));
    expect(scene.lookRevision).toBe(unchanged);
    scene.setModelViews(
      modelViews({
        Main: main,
        Preview: {
          ...EMPTY_VIEW,
          looks: new Map([
            [10, red],
            [12, red],
          ]),
        },
      }),
    );
    expect(scene.lookOf(10)).toBe(gold);
    expect(scene.lookOf(12)).toBe(red);
  });

  it('shows every face in the default look of its body while the materials are hidden, and the looks after', () => {
    const scene = new Scene();
    const gold = look('gold');
    const glass = look('glass');
    scene.setModelViews(modelViews({ Main: { ...EMPTY_VIEW, looks: new Map([[10, gold]]) } }));
    scene.previewLooks(new Map([[11, glass]]));
    const shown = scene.lookTable();
    expect(shown.transmissive).toBe(true);
    const revision = scene.lookRevision;
    scene.setMaterialsShown(false);
    expect(scene.lookRevision).toBeGreaterThan(revision);
    expect(scene.lookOf(10)).toBeUndefined();
    expect(scene.lookOf(11)).toBeUndefined();
    expect(scene.lookRowOf(10, false)).toBe(SOLID_LOOK_ROW);
    expect(scene.lookRowOf(11, true)).toBe(SHEET_LOOK_ROW);
    // Only the defaults: the base variant of the shading draws them, which is always compiled.
    expect(scene.lookTable().count).toBe(2);
    expect(scene.lookTable().features).toBe('');
    const hidden = scene.lookRevision;
    scene.setMaterialsShown(false);
    expect(scene.lookRevision).toBe(hidden);
    scene.setMaterialsShown(true);
    expect(scene.lookOf(10)).toBe(gold);
    expect(scene.lookOf(11)).toBe(glass);
    expect(scene.lookRowOf(10, false)).toBe(scene.lookTable().rowOf(gold));
  });

  it('keeps every face in its row of the look table when a continuous setting of a previewed look changes', () => {
    const scene = new Scene();
    const unit = cube([0, 0, 0], [1, 1, 1]);
    scene.setModelViews(modelViews({ Main: composedView({ bodies: [unit.body], faces: unit.faces }) }));
    const geometry = scene.activeGeometry();
    scene.previewLooks(new Map([[10, look('aluBrushed', { roughness: 0.2 })]]));
    const before = geometry.slots.lookRows(scene.lookRowOf);
    scene.previewLooks(new Map([[10, look('aluBrushed', { roughness: 0.7, scale: 3 })]]));
    expect(sameRows(geometry.slots.lookRows(scene.lookRowOf), before)).toBe(true);
    scene.previewLooks(new Map([[11, look('aluBrushed', { roughness: 0.7 })]]));
    expect(sameRows(geometry.slots.lookRows(scene.lookRowOf), before)).toBe(false);
  });

  it('holds the marks of the analyses and reaches over them in depth', () => {
    const scene = new Scene();
    expect(scene.marks).toBeNull();
    scene.setAnalysisMarks({ lines: [], points: [{ point: [100, 0, 0], style: { color: [0, 0, 0, 1], width: 2 } }] });
    expect(scene.marks?.layers).toHaveLength(1);
    expect(scene.sceneBounds()?.max[0]).toBe(100);
    scene.setAnalysisMarks(null);
    expect(scene.marks).toBeNull();
    expect(scene.sceneBounds()).toBeNull();
  });

  it('keeps the marks shown when an area of new marks is inconsistent', () => {
    const scene = new Scene();
    const shown = {
      lines: [],
      points: [{ point: [1, 2, 3] as const, style: { color: [0, 0, 0, 1] as const, width: 2 } }],
    };
    scene.setAnalysisMarks(shown);
    const broken = { positions: [0, 0, 0], normals: [0, 0, 1], triangles: [0, 1, 2], color: [1, 0, 0, 1] as const };
    expect(() => scene.setAnalysisMarks({ lines: [], points: [], areas: [broken] })).toThrow(
      'area 0: triangle 0 beyond',
    );
    expect(scene.marks?.layers).toHaveLength(1);
    // The marks shown before are still those given: setting them again changes nothing.
    expect(scene.setAnalysisMarks(shown)).toBe(false);
  });

  it('tells a change of the views only where a frame draws them: the active view, the ghost, the overlays', () => {
    const scene = new Scene();
    const main = composedView({ bodies: [box], faces });
    const preview = composedView({ bodies: [body(1, [10, 11])], faces: faces.slice(0, 2) });
    expect(scene.setModelViews(modelViews({ Main: main }))).toBe(true);
    // The preview is drawn neither as the active view nor as a ghost.
    expect(scene.setModelViews(modelViews({ Main: main, Preview: preview }))).toBe(false);
    expect(scene.setGhost([10])).toBe(true);
    expect(scene.setModelViews(modelViews({ Main: main, Preview: composedView({ bodies: [box], faces }) }))).toBe(true);
    expect(scene.setGhost([])).toBe(true);
    expect(scene.setModelViews(modelViews({ Main: main, Preview: preview }))).toBe(false);
    // A face hovered that the active view lacks is drawn from the main view over the model.
    expect(scene.setActiveView('Preview')).toBe(true);
    expect(scene.setEmphasis([{ emphasis: 'hover', names: [15] }])).toBe(true);
    const moved = cube([0, 0, 0], [10, 10, 20]);
    expect(
      scene.setModelViews(
        modelViews({ Main: composedView({ bodies: [moved.body], faces: moved.faces }), Preview: preview }),
      ),
    ).toBe(true);
    expect(scene.setEmphasis([])).toBe(true);
    expect(scene.setModelViews(modelViews({ Main: main, Preview: preview }))).toBe(false);
  });

  it('tells a change of the emphasis only where an object shows another one', () => {
    const scene = new Scene();
    expect(scene.setEmphasis([{ emphasis: 'selected', names: [10, 11] }])).toBe(true);
    const revision = scene.emphasisRevision;
    // Other sets, the same emphasis of every object: the hover wins over the selection either way.
    expect(
      scene.setEmphasis([
        { emphasis: 'selected', names: [11, 10] },
        { emphasis: 'faded', names: [10] },
      ]),
    ).toBe(false);
    expect(scene.emphasisRevision).toBe(revision);
    expect(scene.setEmphasis([{ emphasis: 'selected', names: [10, 11], basePlanes: ['Top'] }])).toBe(true);
    expect(scene.setEmphasis([{ emphasis: 'selected', names: [10, 11], basePlanes: ['Top'], view: 'Main' }])).toBe(
      true,
    );
    expect(scene.emphasisRevision).toBe(revision + 2);
  });

  it('keeps one view per kind and shows the active one', () => {
    const scene = new Scene();
    scene.setModelViews(
      modelViews({
        Main: composedView({ bodies: [box], faces }),
        Preview: composedView({ bodies: [box], faces: faces.slice(0, 2) }),
      }),
    );
    expect(scene.activeGeometry().faces).toHaveLength(6);
    scene.setActiveView('Preview');
    expect(scene.activeView).toBe('Preview');
    expect(scene.activeGeometry().faces).toHaveLength(2);
  });

  it('hides the model: an empty active view, nothing to fit; shown again as it was', () => {
    const scene = new Scene();
    scene.setModelViews(modelViews({ Main: composedView({ bodies: [box], faces }) }));
    const shown = scene.activeGeometry();
    scene.setModelShown(false);
    expect(scene.activeGeometry().faces).toHaveLength(0);
    expect(scene.pivot()).toBeNull();
    scene.setModelShown(true);
    expect(scene.activeGeometry()).toBe(shown);
  });

  it('fits and orbits about the model, or fits the base planes without one', () => {
    const scene = new Scene();
    scene.setBasePlanes(BASE_PLANES);
    expect(scene.pivot()).toBeNull();
    expect(scene.fitPoints()).toHaveLength(12);
    scene.setModelViews(modelViews({ Main: composedView({ bodies: [box], faces }) }));
    expect(scene.pivot()).toEqual([5, 5, 5]);
    expect(scene.fitPoints()).toHaveLength(8);
    expect(scene.sceneBounds()?.max).toEqual([MIN_PLANE_HALF_SIZE, MIN_PLANE_HALF_SIZE, MIN_PLANE_HALF_SIZE]);
  });

  it('fits what is drawn over the view with the model, and without one instead of the base planes', () => {
    const scene = new Scene();
    scene.setBasePlanes(BASE_PLANES);
    expect(scene.fitPoints([[2000, 0, 0]])).toEqual([[2000, 0, 0]]);
    scene.setModelViews(modelViews({ Main: composedView({ bodies: [box], faces }) }));
    expect(scene.fitPoints([[2000, 0, 0]])).toEqual([...scene.fitPoints(), [2000, 0, 0]]);
  });

  it('draws the construction planes of the active view after the base planes, and hides them with the model', () => {
    const scene = new Scene();
    scene.setBasePlanes(BASE_PLANES);
    const frame = { origin: [0, 0, 5], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] } as const;
    scene.setModelViews(modelViews({ Main: composedView({ planes: [{ name: 70, frame }] }) }));
    const owners = scene.planeShapes().map((shape) => shape.owner);
    expect(owners).toHaveLength(BASE_PLANES.length + 1);
    expect(owners.at(-1)).toEqual({ kind: 'plane', name: 70 });
    scene.setActiveView('Preview');
    expect(scene.planeShapes()).toHaveLength(BASE_PLANES.length);
    scene.setActiveView('Main');
    scene.setModelShown(false);
    expect(scene.planeShapes()).toHaveLength(BASE_PLANES.length);
    scene.setModelShown(true);
    const revision = scene.planeRevision;
    scene.setConstructionPlanesShown(false);
    expect(scene.planeRevision).toBe(revision + 1);
    expect(scene.planeShapes()).toHaveLength(BASE_PLANES.length);
    scene.setConstructionPlanesShown(true);
    expect(scene.planeShapes()).toHaveLength(BASE_PLANES.length + 1);
  });

  it('resolves emphasis by name, by base plane, and for a construction plane by its name', () => {
    const scene = new Scene();
    const revision = scene.emphasisRevision;
    scene.setEmphasis([
      { emphasis: 'selected', names: [10], basePlanes: ['Top'] },
      { emphasis: 'hover', names: [10] },
    ]);
    expect(scene.emphasisRevision).toBe(revision + 1);
    expect(scene.codeOfName(10)).toBe(EMPHASIS_HOVER);
    expect(scene.codeOfName(11)).toBe(EMPHASIS_NONE);
    expect(scene.codeOfPlane({ kind: 'basePlane', plane: 'Top' })).toBe(EMPHASIS_SELECTED);
    expect(scene.codeOfPlane({ kind: 'basePlane', plane: 'Front' })).toBe(EMPHASIS_NONE);
    expect(scene.codeOfPlane({ kind: 'plane', name: 10 })).toBe(EMPHASIS_HOVER);
    expect(scene.codeOfPlane({ kind: 'plane', name: 11 })).toBe(EMPHASIS_NONE);
  });
});

describe('preview and reference overlays', () => {
  const { body: box, faces } = cube([0, 0, 0], [10, 10, 10]);
  it('filters exact named objects, keeping a face boundary but only a requested edge or vertex otherwise', () => {
    const state = new ViewState();
    state.set(composedView({ bodies: [box], faces }));
    const face = faces[0];
    if (face === undefined) throw new Error('a cube has faces');
    const edge = face.edges[0];
    const vertex = face.vertices[0];
    if (edge === undefined || vertex === undefined) throw new Error('a cube face has a boundary');
    const selectedFace = assembleViewGeometry(state, new Set([face.face]));
    expect(selectedFace.faces.map((mesh) => mesh.name)).toEqual([face.face]);
    expect(selectedFace.edges).toHaveLength(4);
    const selectedEdge = assembleViewGeometry(state, new Set([edge.edge]));
    expect(selectedEdge.faces).toHaveLength(0);
    expect(selectedEdge.edges.map((line) => line.name)).toEqual([edge.edge]);
    expect(selectedEdge.bounds).not.toBeNull();
    const selectedVertex = assembleViewGeometry(state, new Set([vertex.vertex]));
    expect(selectedVertex.faces).toHaveLength(0);
    expect(selectedVertex.edges).toHaveLength(0);
    expect(selectedVertex.vertices.map((point) => point.name)).toEqual([vertex.vertex]);
    expect(assembleViewGeometry(state, new Set()).cornerCount).toBe(0);
  });

  it('draws only surviving changed faces without tinting the original or its removed faces', () => {
    const scene = new Scene();
    scene.setModelViews(
      modelViews({
        Main: composedView({ bodies: [box], faces }),
        Preview: composedView({ bodies: [box], faces: faces.slice(0, 2) }),
      }),
    );
    const main = scene.activeGeometry();
    const survivor = faces[0]?.face;
    const removed = faces[2]?.face;
    if (survivor === undefined || removed === undefined) throw new Error('cube faces');
    scene.setGhost([survivor, removed]);
    const ghost = scene.ghostGeometry();
    expect(ghost?.faces.map((face) => face.name)).toEqual([survivor]);
    expect(scene.activeGeometry()).toBe(main);
    expect(scene.ghostGeometry()).toBe(ghost);
    scene.setEmphasis([{ emphasis: 'hover', names: [survivor] }]);
    expect(scene.ghostGeometry()).toBe(ghost);
    scene.setGhost([]);
    expect(scene.ghostGeometry()).toBeNull();
  });

  it('highlights consumed edges, vertices and regions from the reference view and drops them on leave', () => {
    const scene = new Scene();
    const sketch = squareSketch(80, 81, [82, 83, 84, 85], 1, 0);
    scene.setModelViews(modelViews({ Base: composedView({ bodies: [box], faces, sketches: [sketch] }) }));
    scene.setActiveView('Preview');
    scene.setReferenceView('Base');
    const edge = faces[0]?.edges[0]?.edge;
    const vertex = faces[0]?.vertices[0]?.vertex;
    if (edge === undefined || vertex === undefined) throw new Error('cube boundary');
    scene.setEmphasis([{ emphasis: 'hover', names: [edge, vertex, 81] }]);
    const [layer] = scene.referenceOverlays();
    expect(layer?.key).toBe('referenceBase');
    expect(layer?.geometry.faces).toHaveLength(0);
    expect(layer?.geometry.edges.map((line) => line.name)).toEqual([edge]);
    expect(layer?.geometry.vertices.map((point) => point.name)).toEqual([vertex]);
    expect(layer?.geometry.regions.map((region) => region.name)).toEqual([81]);
    expect(scene.activeGeometry().edges).toHaveLength(0);
    scene.setEmphasis([]);
    expect(scene.referenceOverlays()).toHaveLength(0);
    scene.setEmphasis([{ emphasis: 'hover', names: [edge] }]);
    scene.setModelShown(false);
    expect(scene.referenceOverlays()).toHaveLength(0);
  });

  it('keeps a selected edge the shown result has consumed, drawn from the source view', () => {
    const scene = new Scene();
    const edge = faces[0]?.edges[0]?.edge;
    if (edge === undefined) throw new Error('cube boundary');
    scene.setModelViews(modelViews({ Base: composedView({ bodies: [box], faces }) }));
    scene.setReferenceView('Base');
    scene.setEmphasis([{ emphasis: 'selected', names: [edge] }]);
    scene.setActiveView('Base');
    expect(scene.referenceOverlays()).toHaveLength(0);
    scene.setActiveView('Preview');
    const [layer] = scene.referenceOverlays();
    expect(layer?.key).toBe('referenceBase');
    expect(layer?.geometry.edges.map((line) => line.name)).toEqual([edge]);
  });

  it('does not fit the camera to what is only hovered from another view, but keeps it within the depth reach', () => {
    const scene = new Scene();
    const edge = faces[0]?.edges[0]?.edge;
    if (edge === undefined) throw new Error('cube boundary');
    scene.setModelViews(modelViews({ Base: composedView({ bodies: [box], faces }) }));
    scene.setReferenceView('Base');
    scene.setActiveView('Preview');
    scene.setEmphasis([{ emphasis: 'hover', names: [edge] }]);
    expect(scene.pivot()).toBeNull();
    expect(scene.sceneBounds()).not.toBeNull();
  });

  it('draws explicitly hovered source faces over the model even when their names are also active', () => {
    const scene = new Scene();
    const main = composedView({ bodies: [box], faces });
    scene.setModelViews(modelViews({ Main: main, Base: main, Preview: main }));
    const first = faces[0]?.face;
    const second = faces[1]?.face;
    if (first === undefined || second === undefined) throw new Error('cube faces');
    scene.setEmphasis([
      { emphasis: 'hover', names: [first], view: 'Base' },
      { emphasis: 'hover', names: [second], view: 'Preview' },
    ]);
    expect(
      scene.referenceOverlays().map((layer) => [layer.key, layer.geometry.faces.map((face) => face.name)]),
    ).toEqual([
      ['referenceBase', [first]],
      ['referencePreview', [second]],
    ]);
    scene.setEmphasis([{ emphasis: 'hover', names: [first] }]);
    expect(scene.referenceOverlays()).toHaveLength(0);
  });

  it('picks only original edges and planes even while a different result and ghost are displayed', () => {
    const scene = new Scene();
    const original = composedView({ bodies: [box], faces });
    const previewFaces = faces.map((face) => ({
      ...face,
      face: face.face + 100,
      edges: face.edges.map((edge) => ({ ...edge, edge: edge.edge + 100 })),
    }));
    const previewBody = { ...box, faces: previewFaces.map((face) => face.face) };
    const plane = { name: 90, frame: basePlaneView('Front').frame };
    scene.setModelViews(
      modelViews({
        Base: original,
        Preview: composedView({ bodies: [previewBody], faces: previewFaces, planes: [plane] }),
      }),
    );
    scene.setPickView('Base');
    scene.setReferenceView('Base');
    scene.setActiveView('Base');
    scene.setGhost([...previewBody.faces, 90]);
    expect(scene.activeGeometry()).toBe(scene.geometry('Base'));
    expect(scene.pickingGeometry()).toBe(scene.geometry('Base'));
    expect(scene.pickingGeometry().edges.every((edge) => edge.name < 100)).toBe(true);
    expect(scene.planeShapes()).toHaveLength(1);
    expect(scene.pickingPlaneShapes()).toHaveLength(0);
    scene.setActiveView('Preview');
    expect(scene.activeGeometry()).toBe(scene.geometry('Preview'));
    expect(scene.pickingGeometry()).toBe(scene.geometry('Base'));
    scene.setPickView(null);
    expect(scene.pickingGeometry()).toBe(scene.geometry('Preview'));
  });

  it('updates filtered overlays when meshes change and shows a newly previewed plane', () => {
    const scene = new Scene();
    const name = faces[0]?.face;
    if (name === undefined) throw new Error('cube faces');
    scene.setGhost([name]);
    scene.setModelViews(modelViews({ Preview: composedView({ bodies: [box], faces }) }));
    expect(scene.ghostGeometry()?.faces).toHaveLength(1);
    scene.setModelViews(modelViews({ Preview: composedView({}) }));
    expect(scene.ghostGeometry()).toBeNull();
    const plane = { name: 90, frame: basePlaneView('Front').frame };
    scene.setGhost([90]);
    scene.setModelViews(modelViews({ Preview: composedView({ planes: [plane] }) }));
    expect(scene.planeShapes()).toHaveLength(1);
    expect(scene.activeGeometry().planes).toHaveLength(0);
  });
});
