// A small solved sketch for the tests of the sketcher (used by tests only): a line 1000 from (0, 0) to (10, 0) on
// points 1 and 2, a line 4 from (0, 5) to (10, 5) on points 3 and 5, a circle 6 of radius 3 around point 7 at (20, 0),
// an arc 8 around point 9 at (30, 0) from point 10 at (32, 0) over point 11 at (30, 2) to point 12 at (28, 0), a
// horizontal constraint 13 on line 1000 and a distance 14 of 10 between points 1 and 2; the origin is point 50. In the
// model before it lie a vertex 200, a straight edge 201, a circular edge 202, a planar face 203, an elliptical edge 204
// and a curved face 209, all of body 205, and a construction plane 208. The same sketch as a Surface Sketch has turns
// 40 apart along x and copies the kernel made on turn +1; as one on a cone its turns lie a quarter turn apart about the
// origin. With a pattern the circle is repeated once along x.
import type { LaidFacesView, NameId, Revived, SketchPatternView, SketchView } from '@purrametric/protocol';
import type { ViewObject } from '@purrametric/store';

import { DEFAULT_CHAMFER } from './chamfer-tool';
import { NO_OUTSIDE_CURVES } from './guides';
import { lookupSketch, type SketchLookup } from './sketch-model';
import {
  DEFAULT_BRIDGE_END,
  DEFAULT_FILLET_RADIUS,
  DEFAULT_POLYGON_SIDES,
  DEFAULT_SPLINE_DEGREE,
  DEFAULT_TEXT_FONT,
  samePosition,
  type ToolContext,
} from './tools';
import { FLAT } from './space';

const NO_POLYLINE = new Float32Array(0);

/** The test sketch. */
export const TEST_SKETCH: Revived<SketchView> = {
  feature: 100,
  space: 'planar',
  frame: { origin: [0, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] },
  points: [
    { name: 50, position: [0, 0, 0], defined: true, derivation: null, copy: null, instance: null },
    { name: 1, position: [0, 0, 0], defined: true, derivation: null, copy: null, instance: null },
    { name: 2, position: [10, 0, 0], defined: false, derivation: null, copy: null, instance: null },
    { name: 3, position: [0, 5, 0], defined: false, derivation: null, copy: null, instance: null },
    { name: 5, position: [10, 5, 0], defined: false, derivation: null, copy: null, instance: null },
    { name: 7, position: [20, 0, 0], defined: false, derivation: null, copy: null, instance: null },
    { name: 9, position: [30, 0, 0], defined: false, derivation: null, copy: null, instance: null },
    { name: 10, position: [32, 0, 0], defined: false, derivation: null, copy: null, instance: null },
    { name: 11, position: [30, 2, 0], defined: false, derivation: null, copy: null, instance: null },
    { name: 12, position: [28, 0, 0], defined: false, derivation: null, copy: null, instance: null },
  ],
  origin: 50,
  entities: [
    {
      name: 1000,
      geometry: { type: 'line', start: 1, end: 2 },
      construction: false,
      defined: false,
      polylines: [new Float32Array([0, 0, 0, 10, 0, 0])],
      derivation: null,
      copy: null,
      instance: null,
    },
    {
      name: 4,
      geometry: { type: 'line', start: 3, end: 5 },
      construction: false,
      defined: false,
      polylines: [new Float32Array([0, 5, 0, 10, 5, 0])],
      derivation: null,
      copy: null,
      instance: null,
    },
    {
      name: 6,
      geometry: { type: 'circle', center: 7, radius: 3 },
      construction: false,
      defined: false,
      polylines: [NO_POLYLINE],
      derivation: null,
      copy: null,
      instance: null,
    },
    {
      name: 8,
      geometry: { type: 'arc', center: 9, start: 10, mid: 11, end: 12 },
      construction: false,
      defined: false,
      polylines: [NO_POLYLINE],
      derivation: null,
      copy: null,
      instance: null,
    },
  ],
  constraints: [
    { name: 13, constraint: { type: 'horizontalLine', line: 1000 }, dimension: null },
    {
      name: 14,
      constraint: { type: 'pointPointDistance', a: 1, b: 2, value: 10 },
      dimension: {
        value: 10,
        geometry: { type: 'linear', a: [0, 0, 0], b: [10, 0, 0], axis: null },
        anchor: [5, 0, 0],
        label: [0, -3, 0],
        expression: null,
      },
    },
  ],
  regions: [],
  created: [],
  previewed: [],
  derivations: [],
  patterns: [],
  canUndo: false,
  canRedo: false,
  revision: 0,
  surface: null,
};

/** The freeform curve of `withFreeformOf`. */
export const PARALLEL = 900;

/**
 * The test sketch with a freeform curve `PARALLEL` from point 3 to point 5 of a derivation 90 of the kind `type` from
 * the elliptical edge of the model; line 4, which joins the same points, belongs to it as well.
 */
export function withFreeformOf(type: 'offset' | 'convert'): Revived<SketchView> {
  const derivation = 90;
  const kind = type === 'offset' ? ({ type, distance: 2 } as const) : ({ type } as const);
  const others = TEST_SKETCH.entities.filter((entity) => entity.name !== 4);
  const line = TEST_SKETCH.entities.find((entity) => entity.name === 4);
  if (!line) {
    throw new Error('the test sketch has line 4');
  }
  return {
    ...TEST_SKETCH,
    entities: [
      ...others,
      { ...line, derivation },
      {
        name: PARALLEL,
        geometry: { type: 'fixedCurve', ends: [3, 5] },
        construction: false,
        defined: true,
        polylines: [new Float32Array([0, 5, 0, 5, 7, 0, 10, 5, 0])],
        derivation,
        copy: null,
        instance: null,
      },
    ],
    derivations: [{ name: derivation, kind, sources: [204], construction: false, held: false, link: null }],
  };
}

/**
 * The sketch of `withFreeformOf('offset')` with the offset taken from circle 6 of the sketch itself in place of an edge
 * of the model.
 */
export function withOwnOffset(): Revived<SketchView> {
  const sketch = withFreeformOf('offset');
  const derivations = sketch.derivations.map((derivation) => ({ ...derivation, sources: [], ownSources: [6] }));
  return { ...sketch, derivations };
}

/** The distance ratio of `RATIO_SKETCH`. */
export const RATIO = 15;

/**
 * The test sketch with a distance ratio 15 of 0.5 between the distance from point 1 to point 2 and that from point 3
 * to point 5, drawn along the first, as the kernel measures it, with its label 3 below its middle.
 */
export const RATIO_SKETCH: Revived<SketchView> = {
  ...TEST_SKETCH,
  constraints: [
    ...TEST_SKETCH.constraints,
    {
      name: RATIO,
      constraint: { type: 'distanceRatio', a: 1, b: 2, c: 3, d: 5, parts: 3, value: 0.5 },
      dimension: {
        value: 0.5,
        geometry: { type: 'linear', a: [0, 0, 0], b: [10, 0, 0], axis: null },
        anchor: [5, 0, 0],
        label: [0, -3, 0],
        expression: null,
      },
    },
  ],
};

/**
 * The names of a pattern of the circle 6 of the test sketch, every 15 along x, three with the last one skipped: its
 * step with the dimension of it, and the one instance it has.
 */
const PATTERN_NAMES = {
  name: 80,
  step: 81,
  dimension: 83,
  instances: [{ entity: 84, point: 85 }],
} as const;

/** The pattern of `PATTERN_SKETCH` with its names, as the kernel sends it. */
export const PATTERN = {
  ...PATTERN_NAMES,
  view: {
    name: PATTERN_NAMES.name,
    seeds: [6],
    layout: {
      type: 'linear',
      first: { step: { entity: PATTERN_NAMES.step, dimension: PATTERN_NAMES.dimension, spacing: 'step' }, count: 3 },
      second: null,
    },
    expressions: { first: null, second: null, distance: null },
    skipped: [{ first: 3, second: 1 }],
    instances: [
      { index: { first: 2, second: 1 }, position: [35, 0, 0] },
      { index: { first: 3, second: 1 }, position: [50, 0, 0] },
    ],
  } satisfies Revived<SketchPatternView>,
};

/** What the objects of the instance of the pattern repeat. */
function instanceOf(of: NameId) {
  return { pattern: PATTERN.name, of, index: { first: 2, second: 1 } };
}

/** The test sketch with the pattern `PATTERN`: its step from the centre of the circle to that of the instance. */
export const PATTERN_SKETCH: Revived<SketchView> = {
  ...TEST_SKETCH,
  points: [
    ...TEST_SKETCH.points,
    ...PATTERN.instances.map(({ point }) => ({
      name: point,
      position: [35, 0, 0] as const,
      defined: false,
      derivation: null,
      copy: null,
      instance: instanceOf(7),
    })),
  ],
  entities: [
    ...TEST_SKETCH.entities,
    {
      name: PATTERN.step,
      geometry: { type: 'line', start: 7, end: 85 },
      construction: true,
      defined: false,
      polylines: [new Float32Array([20, 0, 0, 35, 0, 0])],
      derivation: null,
      copy: null,
      instance: null,
    },
    ...PATTERN.instances.map(({ entity, point }) => ({
      name: entity,
      geometry: { type: 'circle', center: point, radius: 3 } as const,
      construction: false,
      defined: false,
      polylines: [new Float32Array([38, 0, 0, 35, 3, 0, 32, 0, 0])],
      derivation: null,
      copy: null,
      instance: instanceOf(6),
    })),
  ],
  constraints: [
    ...TEST_SKETCH.constraints,
    {
      name: PATTERN.dimension,
      constraint: { type: 'pointPointDistance', a: 7, b: 85, value: 15 },
      dimension: {
        value: 15,
        geometry: { type: 'linear', a: [20, 0, 0], b: [35, 0, 0], axis: null },
        anchor: [27.5, 0, 0],
        label: [0, -3, 0],
        expression: null,
      },
    },
  ],
  patterns: [PATTERN.view],
};

/** The name of the first line (its number differs from its points', so that tests tell them apart). */
export const LINE_1 = 1000;

/**
 * The Face 1 of a Surface Sketch laid as the square from (−5, −5) to (15, 5), with a join and an end of the main turn.
 */
export const LAID_SQUARE: Revived<LaidFacesView> = {
  faces: [
    {
      face: 1,
      flat: new Float32Array([-5, -5, 15, -5, 15, 5, -5, 5]),
      positions: new Float32Array(12),
      normals: new Float32Array(12),
      sideNormals: new Float32Array(18),
      triangles: new Uint32Array([0, 1, 2, 0, 2, 3]),
      outline: [new Uint32Array([0, 1, 2, 3])],
      changes: new Float32Array(8),
    },
  ],
  joins: [new Float32Array([5, -5, 5, 5])],
  ends: [new Float32Array([15, -5, 15, 5])],
};

/**
 * The test sketch as a Surface Sketch whose turns lie 40 apart along x: turn −1 shown in the whole plane, turn +1 only
 * within x from 35 to 55, which holds the copies of what lies from x = −5 to 15; with a point 60 and a line 61 the
 * kernel made as copies of point 2 and line 1000 on turn +1.
 */
export const SURFACE_SKETCH: Revived<SketchView> = {
  ...TEST_SKETCH,
  points: [
    ...TEST_SKETCH.points,
    { name: 60, position: [50, 0, 0], defined: false, derivation: null, copy: { of: 2, turn: 1 }, instance: null },
  ],
  entities: [
    ...TEST_SKETCH.entities,
    {
      name: 61,
      geometry: { type: 'line', start: 60, end: 60 },
      construction: false,
      defined: false,
      polylines: [new Float32Array([40, 0, 0, 50, 0, 0])],
      derivation: null,
      copy: { of: 1000, turn: 1 },
      instance: null,
    },
  ],
  surface: {
    laid: null,
    turns: [
      { turn: -1, motion: [1, 0, -40, 0], label: [-35, 0], clip: null },
      { turn: 0, motion: [1, 0, 0, 0], label: null, clip: null },
      {
        turn: 1,
        motion: [1, 0, 40, 0],
        label: [45, 0],
        clip: [
          [35, -10],
          [55, -10],
          [55, 10],
          [35, 10],
        ],
      },
    ],
    cut: null,
    faceCount: 1,
    largestStrain: null,
    largestAngleChange: null,
    goesAround: true,
  },
};

/** The lookup of the Surface Sketch of the tests. */
export const SURFACE_LOOKUP: SketchLookup = lookupSketch(SURFACE_SKETCH);

/**
 * The test sketch as a Surface Sketch whose turns lie about the origin, as on a cone: turn 1 turned by a quarter turn
 * counterclockwise, turn −1 clockwise; the cut lies beyond the sketch.
 */
export const ROUND_SKETCH: Revived<SketchView> = {
  ...TEST_SKETCH,
  surface: {
    laid: null,
    turns: [
      { turn: -1, motion: [0, -1, 0, 0], label: null, clip: null },
      { turn: 0, motion: [1, 0, 0, 0], label: null, clip: null },
      { turn: 1, motion: [0, 1, 0, 0], label: null, clip: null },
    ],
    cut: null,
    faceCount: 1,
    largestStrain: null,
    largestAngleChange: null,
    goesAround: true,
  },
};

/** The lookup of the Surface Sketch of the tests whose turns lie about the origin. */
export const ROUND_LOOKUP: SketchLookup = lookupSketch(ROUND_SKETCH);

/** The lookup of the test sketch. */
export const TEST_LOOKUP: SketchLookup = lookupSketch(TEST_SKETCH);

/** What the tools read, on the test sketch without a selection: every option as it is until the user sets it. */
export const TOOL_CONTEXT: ToolContext = {
  construction: false,
  text: { text: 'Text', font: DEFAULT_TEXT_FONT, height: 10 },
  selection: [],
  polygonSides: DEFAULT_POLYGON_SIDES,
  splineDegree: DEFAULT_SPLINE_DEGREE,
  filletRadius: DEFAULT_FILLET_RADIUS,
  chamfer: DEFAULT_CHAMFER,
  bridgeEnds: [DEFAULT_BRIDGE_END, DEFAULT_BRIDGE_END],
  mirrorPicks: 'sources',
  editedPattern: null,
  pattern: null,
  activeField: null,
  plane: FLAT,
  lookup: TEST_LOOKUP,
  outside: NO_OUTSIDE_CURVES,
  sameClick: samePosition,
};

/** The objects of the model before the test sketch. */
export const MODEL = {
  vertex: 200,
  line: 201,
  circle: 202,
  face: 203,
  ellipse: 204,
  spline: 206,
  splineEnd: 207,
  plane: 208,
  curvedFace: 209,
  helix: 210,
  arc: 211,
} as const;

/** The body of the model before the test sketch, which every object of it belongs to. */
const MODEL_BODIES: ReadonlySet<NameId> = new Set([205]);

/** The objects of the model before the test sketch, as the view of the model offers them. */
export const TEST_OUTSIDE: ReadonlyMap<NameId, ViewObject> = new Map<NameId, ViewObject>([
  [MODEL.vertex, { kind: 'vertex', bodies: MODEL_BODIES }],
  [MODEL.line, { kind: 'edge', curve: 'line', closed: false, bodies: MODEL_BODIES }],
  [MODEL.circle, { kind: 'edge', curve: 'circle', closed: true, bodies: MODEL_BODIES }],
  [MODEL.arc, { kind: 'edge', curve: 'circle', closed: false, bodies: MODEL_BODIES }],
  [MODEL.face, { kind: 'face', planar: true, bodies: MODEL_BODIES }],
  [MODEL.curvedFace, { kind: 'face', planar: false, bodies: MODEL_BODIES }],
  [MODEL.plane, { kind: 'plane' }],
  [MODEL.ellipse, { kind: 'edge', curve: 'ellipse', closed: false, bodies: MODEL_BODIES }],
  [MODEL.spline, { kind: 'sketchCurve', curve: 'nurbs', closed: false }],
  [MODEL.splineEnd, { kind: 'sketchPoint' }],
  [MODEL.helix, { kind: 'curve', closed: false }],
]);

/** The lookup of the test sketch with the model before it. */
export const MODEL_LOOKUP: SketchLookup = lookupSketch(TEST_SKETCH, TEST_OUTSIDE);

/** The planes of the frame of the test sketch made spatial, by the base plane each is. */
export const FRAME_PLANES = { Top: 61, Right: 62, Front: 63 } as const;

/** The test sketch as a 3D sketch: the same objects, and the planes of its frame. */
export const SPATIAL_SKETCH: Revived<SketchView> = {
  ...TEST_SKETCH,
  space: 'spatial',
  entities: [
    ...TEST_SKETCH.entities,
    ...(
      [
        ['Top', [0, 0, 1]],
        ['Right', [1, 0, 0]],
        ['Front', [0, 1, 0]],
      ] as const
    ).map(([base, normal]) => ({
      name: FRAME_PLANES[base],
      geometry: { type: 'fixedPlane' as const, origin: [0, 0, 0] as const, normal, base },
      construction: true,
      defined: true,
      polylines: [],
      derivation: null,
      copy: null,
      instance: null,
    })),
  ],
};

/** The lookup of the 3D test sketch with the model before it. */
export const SPATIAL_LOOKUP: SketchLookup = lookupSketch(SPATIAL_SKETCH, TEST_OUTSIDE);
