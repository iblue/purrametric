// A small solved sketch for the tests of the sketcher (used by tests only): a line 1000 from (0, 0) to (10, 0) on
// points 1 and 2, a line 4 from (0, 5) to (10, 5) on points 3 and 5, a circle 6 of radius 3 around point 7 at (20, 0),
// an arc 8 around point 9 at (30, 0) from point 10 at (32, 0) over point 11 at (30, 2) to point 12 at (28, 0), a
// horizontal constraint 13 on line 1000 and a distance 14 of 10 between points 1 and 2; the origin is point 50.
import type { Revived, SketchView } from '@purrametric/protocol';

import { lookupSketch, type SketchLookup } from './sketch-model';

const NO_POLYLINE = new Float32Array(0);

/** The test sketch. */
export const TEST_SKETCH: Revived<SketchView> = {
  feature: 100,
  frame: { origin: [0, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] },
  points: [
    { name: 50, position: [0, 0, 0], defined: true },
    { name: 1, position: [0, 0, 0], defined: true },
    { name: 2, position: [10, 0, 0], defined: false },
    { name: 3, position: [0, 5, 0], defined: false },
    { name: 5, position: [10, 5, 0], defined: false },
    { name: 7, position: [20, 0, 0], defined: false },
    { name: 9, position: [30, 0, 0], defined: false },
    { name: 10, position: [32, 0, 0], defined: false },
    { name: 11, position: [30, 2, 0], defined: false },
    { name: 12, position: [28, 0, 0], defined: false },
  ],
  origin: 50,
  entities: [
    {
      name: 1000,
      geometry: { type: 'line', start: 1, end: 2 },
      construction: false,
      defined: false,
      polyline: new Float32Array([0, 0, 0, 10, 0, 0]),
    },
    {
      name: 4,
      geometry: { type: 'line', start: 3, end: 5 },
      construction: false,
      defined: false,
      polyline: new Float32Array([0, 5, 0, 10, 5, 0]),
    },
    {
      name: 6,
      geometry: { type: 'circle', center: 7, radius: 3 },
      construction: false,
      defined: false,
      polyline: NO_POLYLINE,
    },
    {
      name: 8,
      geometry: { type: 'arc', center: 9, start: 10, mid: 11, end: 12 },
      construction: false,
      defined: false,
      polyline: NO_POLYLINE,
    },
  ],
  constraints: [
    { name: 13, constraint: { type: 'horizontalLine', line: 1000 }, dimension: null },
    {
      name: 14,
      constraint: { type: 'pointPointDistance', a: 1, b: 2, value: 10 },
      dimension: {
        value: 10,
        geometry: { type: 'linear', a: [0, 0], b: [10, 0], axis: null },
        anchor: [5, 0],
        label: [0, -3],
      },
    },
  ],
  regions: [],
  created: [],
  conflicting: [],
  canUndo: false,
  canRedo: false,
};

/** The name of the first line (its number differs from its points', so that tests tell them apart). */
export const LINE_1 = 1000;

/** The lookup of the test sketch. */
export const TEST_LOOKUP: SketchLookup = lookupSketch(TEST_SKETCH);
