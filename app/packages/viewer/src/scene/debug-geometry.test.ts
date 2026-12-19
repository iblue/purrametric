import { describe, expect, it } from 'vitest';

import {
  cube,
  debugArrow,
  debugFrame,
  debugPoints,
  debugPolyline,
  debugQuad,
  debugValue,
  composedView,
  modelViews,
} from '../testing/fixtures';
import { assembleDebugGeometry } from './debug-geometry';
import { CORNER_NORMAL, CORNER_POSITION, CORNER_SIDE_0, CORNER_SLOT, CORNER_STRIDE } from './face-corners';
import { SEGMENT_VERTICES, SLOT_VERTEX_STRIDE } from './view-geometry';

/** The floats of a segment record. */
const SEGMENT_RECORD = SEGMENT_VERTICES * SLOT_VERTEX_STRIDE;
import { Scene } from './scene';

const FACE_3 = { kind: 'Face', index: 3 } as const;

/**
 * The sides of a mesh in a test of size: more than a function call takes as arguments in the engines (V8 takes about
 * 120 000), as many as a face of a quarter of a million points has.
 */
const MANY_SIDES = 800_000;

/** A debug value of one square of side 1 at the height `z`, with numbers of its own. */
const squareAt = (z: number) =>
  debugValue('quad', [
    debugQuad(
      [
        [0, 0, z],
        [1, 0, z],
        [1, 1, z],
        [0, 1, z],
      ],
      FACE_3,
    ),
  ]);

describe('assembleDebugGeometry', () => {
  it('keeps the tree a ray has built of a mesh that is read again with the same numbers', () => {
    const first = assembleDebugGeometry([squareAt(0)]);
    const down = { origin: [0.5, 0.25, 9] as const, direction: [0, 0, -1] as const };
    expect(first.meshes[0]?.tree.nearest(down, Infinity, () => true)?.t).toBe(9);
    expect(assembleDebugGeometry([squareAt(0)], first).meshes[0]?.tree.built).toBe(true);
    expect(assembleDebugGeometry([squareAt(2)], first).meshes[0]?.tree.built).toBe(false);
  });

  it('draws a value on the model as lines and dots without triangles, one placed freely with triangles', () => {
    const shapes = [
      debugQuad(
        [
          [0, 0, 0],
          [1, 0, 0],
          [1, 1, 0],
          [0, 1, 0],
        ],
        FACE_3,
      ),
      debugPoints([
        [0, 0, 0],
        [1, 0, 0],
        [1, 1, 0],
      ]),
      debugPolyline([
        [0, 0, 0],
        [1, 1, 0],
      ]),
    ];
    const debug = assembleDebugGeometry([
      debugValue('placed freely', shapes),
      debugValue('on the model', shapes, [], 'onModel'),
    ]);
    const [free, onModel] = debug.layers;
    expect([free?.placement, onModel?.placement]).toEqual(['free', 'onModel']);
    expect(free?.cornerCount).toBe(6);
    expect(free?.dotCount).toBe(0);
    expect(onModel?.cornerCount).toBe(0);
    expect(onModel?.segmentCount).toBe(free?.segmentCount);
    // A dot is a segment from a point to itself.
    expect(onModel?.dotCount).toBe(3);
    const dots = onModel?.dots ?? new Float32Array();
    for (let d = 0; d < 3; d++) {
      const record = dots.subarray(d * SEGMENT_RECORD, (d + 1) * SEGMENT_RECORD);
      expect(record.subarray(SLOT_VERTEX_STRIDE, SLOT_VERTEX_STRIDE + 3)).toEqual(record.subarray(0, 3));
    }
    // Both stay pickable alike.
    expect(debug.meshes.map((m) => m.value)).toEqual([0, 1]);
    expect(debug.points.map((p) => p.value)).toEqual([0, 0, 0, 1, 1, 1]);
  });

  it('takes a value with more segments than a call takes arguments', () => {
    const positions = new Float32Array(MANY_SIDES * 6);
    for (let i = 0; i < MANY_SIDES; i++) {
      positions[i * 6 + 3] = 1;
    }
    const debug = assembleDebugGeometry([
      debugValue('the sides of a large mesh', [{ object: null, geometry: { type: 'segments', positions } }]),
    ]);
    expect(debug.polylines).toHaveLength(MANY_SIDES);
    expect(debug.bounds).toEqual({ min: [0, 0, 0], max: [1, 0, 0] });
  });

  it('keeps each shape with its value, its index and its object', () => {
    const debug = assembleDebugGeometry([
      debugValue('a curve', [
        debugPolyline([
          [0, 0, 0],
          [1, 0, 0],
        ]),
      ]),
      debugValue('a world', [
        debugQuad(
          [
            [0, 0, 0],
            [1, 0, 0],
            [1, 1, 0],
            [0, 1, 0],
          ],
          FACE_3,
        ),
        debugPoints([
          [2, 0, 0],
          [3, 0, 0],
        ]),
        debugFrame([0, 0, 5]),
      ]),
    ]);
    expect(debug.polylines.map((p) => [p.value, p.shape, p.object])).toEqual([[0, 0, null]]);
    expect(debug.meshes.map((m) => [m.value, m.shape, m.object])).toEqual([[1, 0, FACE_3]]);
    expect(debug.meshes[0]?.bounds).toEqual({ min: [0, 0, 0], max: [1, 1, 0] });
    // One point per point of a shape of points, and the origin of a frame.
    expect(debug.points.map((p) => [p.value, p.shape, p.point])).toEqual([
      [1, 1, [2, 0, 0]],
      [1, 1, [3, 0, 0]],
      [1, 2, [0, 0, 5]],
    ]);
    expect(debug.frames.map((f) => f.shape)).toEqual([2]);
    expect(debug.bounds).toEqual({ min: [0, 0, 0], max: [3, 1, 5] });
  });

  it('draws the shaft of an arrow as a polyline and keeps its ends for the head', () => {
    const debug = assembleDebugGeometry([debugValue('vector (0, 0, -2)', [debugArrow([0, 0, 0], [0, 0, -2])])]);
    expect(debug.polylines.map((p) => [p.value, p.shape, Array.from(p.points)])).toEqual([[0, 0, [0, 0, 0, 0, 0, -2]]]);
    expect(debug.arrows.map((a) => [a.value, a.shape, a.start, a.tip])).toEqual([[0, 0, [0, 0, 0], [0, 0, -2]]]);
    expect(debug.layers[0]?.segmentCount).toBe(1);
    expect(debug.bounds).toEqual({ min: [0, 0, -2], max: [0, 0, 0] });
  });

  it('draws every segment of a shape of segments as a polyline of its two points', () => {
    const positions = Float32Array.from([0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 2, 0]);
    const debug = assembleDebugGeometry([
      debugValue('the tessellation of a face', [{ object: null, geometry: { type: 'segments', positions } }]),
    ]);
    expect(debug.polylines.map((p) => Array.from(p.points))).toEqual([
      [0, 0, 0, 1, 0, 0],
      [0, 1, 0, 0, 2, 0],
    ]);
    expect(debug.layers[0]?.segmentCount).toBe(2);
  });

  it('assembles no values to nothing', () => {
    const debug = assembleDebugGeometry([]);
    expect(debug.meshes).toEqual([]);
    expect(debug.layers).toEqual([]);
    expect(debug.bounds).toBeNull();
  });

  it('gives every value a layer of corner records and segments, without side corrections', () => {
    const quad = debugQuad([
      [0, 0, 0],
      [1, 0, 0],
      [1, 1, 0],
      [0, 1, 0],
    ]);
    const curve = debugPolyline([
      [0, 0, 1],
      [1, 0, 1],
      [2, 0, 1],
    ]);
    const debug = assembleDebugGeometry([
      debugValue('a surface and a curve', [quad, curve]),
      debugValue('a point', [debugPoints([[0, 0, 0]])]),
    ]);
    const [first, second] = debug.layers;
    expect(first?.cornerCount).toBe(6);
    expect(first?.segmentCount).toBe(2);
    // The second segment runs from the second point to the third, in slot 0.
    expect(Array.from(first?.segments.slice(SEGMENT_RECORD, 2 * SEGMENT_RECORD) ?? [])).toEqual([
      1, 0, 1, 0, 2, 0, 1, 0,
    ]);
    const record = (corner: number): number[] =>
      Array.from(first?.corners.slice(corner * CORNER_STRIDE, (corner + 1) * CORNER_STRIDE) ?? []);
    expect(record(1).slice(CORNER_POSITION, CORNER_POSITION + 3)).toEqual([1, 0, 0]);
    expect(record(1).slice(CORNER_NORMAL, CORNER_NORMAL + 3)).toEqual([0, 0, 1]);
    expect(
      record(1)
        .slice(CORNER_SIDE_0, CORNER_SLOT + 1)
        .every((x) => x === 0),
    ).toBe(true);
    expect(second?.cornerCount).toBe(0);
    expect(second?.segmentCount).toBe(0);
  });
});

describe('Scene with debug values', () => {
  it('fits and orbits about the model and the debug values, until they are hidden', () => {
    const scene = new Scene();
    const { body, faces } = cube([0, 0, 0], [10, 10, 10]);
    scene.setModelViews(modelViews({ Main: composedView({ bodies: [body], faces }) }));
    scene.setDebug([debugValue('a point', [debugPoints([[30, 10, 10]])])]);
    expect(scene.debug?.points).toHaveLength(1);
    expect(scene.pivot()).toEqual([15, 5, 5]);
    scene.setDebug([]);
    expect(scene.debug).toBeNull();
    expect(scene.pivot()).toEqual([5, 5, 5]);
  });
});
