import {
  composeView,
  EMPTY_VIEW,
  EMPTY_VIEWS,
  type FeatureView,
  type NameNode,
  type PartView,
  type Revived,
  type SketchView,
} from '@purrametric/protocol';
import { mesh } from '@purrametric/protocol/testing';
import { describe, expect, it } from 'vitest';

import { bodiesOf, type HoverSource, hoveredObjects, hoveredRows, makersOf, type ViewHoverSource } from './hover';
import { MODEL_MODE } from './mode';
import { addNames, EMPTY_NAMES } from './names';

const SKETCH = 1;
const LINE = 2;
const EXTRUDE_1 = 3;
const SIDE = 4;
const END = 5;
const EDGE = 6;
const VERTEX = 7;
const MERGED = 8;
const LINKED = 9;
const EXTRUDE_2 = 10;
const BODY_1 = 11;
const REGION = 12;
const OTHER_SIDE = 13;
const SHARED_EDGE = 14;
const BODY_2 = 15;
const PLANE = 16;
const HELIX = 17;
const SKETCH_POINT = 17;
const UNKNOWN = 99;

const NODES: NameNode[] = [
  { id: SKETCH, body: { type: 'numbered', owner: null, kind: 'Sketch', number: 1 } },
  { id: LINE, body: { type: 'numbered', owner: SKETCH, kind: 'Line', number: 1 } },
  { id: EXTRUDE_1, body: { type: 'numbered', owner: null, kind: 'Extrude', number: 1 } },
  { id: SIDE, body: { type: 'created', creator: EXTRUDE_1, role: 'Side', sources: [LINE] } },
  { id: END, body: { type: 'created', creator: EXTRUDE_1, role: 'End', sources: [REGION] } },
  { id: EDGE, body: { type: 'edge', faces: [SIDE, END] } },
  { id: VERTEX, body: { type: 'vertex', around: [SIDE, END] } },
  { id: MERGED, body: { type: 'merged', parts: [SIDE, END] } },
  {
    id: LINKED,
    body: {
      type: 'linked',
      base: END,
      link: {
        kind: 'Piece',
        feature: EXTRUDE_2,
        evidence: { kind: 'Stored', names: [], numbers: [] },
        rank: null,
        ambiguous: false,
      },
    },
  },
  { id: EXTRUDE_2, body: { type: 'numbered', owner: null, kind: 'Extrude', number: 2 } },
  { id: BODY_1, body: { type: 'created', creator: EXTRUDE_1, role: 'Body', sources: [] } },
  { id: REGION, body: { type: 'created', creator: SKETCH, role: 'Region', sources: [] } },
  { id: OTHER_SIDE, body: { type: 'created', creator: EXTRUDE_2, role: 'Side', sources: [] } },
  { id: SKETCH_POINT, body: { type: 'numbered', owner: SKETCH, kind: 'SketchPoint', number: 1 } },
  { id: SHARED_EDGE, body: { type: 'edge', faces: [SIDE, OTHER_SIDE] } },
  { id: PLANE, body: { type: 'numbered', owner: null, kind: 'Plane', number: 1 } },
  { id: HELIX, body: { type: 'numbered', owner: null, kind: 'Helix', number: 1 } },
];

const TABLE = addNames(EMPTY_NAMES, NODES);

/** Two bodies touching along an edge, and the sketch the first was extruded from. */
const VIEW = composeView(EMPTY_VIEW, {
  kind: 'Main',
  reset: true,
  bodies: [
    { name: BODY_1, solid: true, faces: [SIDE, END] },
    { name: BODY_2, solid: true, faces: [OTHER_SIDE] },
  ],
  faces: [
    mesh(SIDE, BODY_1, [EDGE, SHARED_EDGE], [VERTEX]),
    mesh(END, BODY_1, [EDGE], [VERTEX]),
    mesh(OTHER_SIDE, BODY_2, [SHARED_EDGE], []),
  ],
  removedFaces: [],
  threads: [],
  looks: [],
  faceLooks: [],
  bounds: null,
  sketches: [
    {
      feature: SKETCH,
      regionGaps: [],
      pieces: [],
      frame: { origin: [0, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] },
      points: [{ point: SKETCH_POINT, position: [0, 0, 0] }],
      curves: [{ entity: LINE, curve: 'line', polylines: [new Float32Array(0)], middle: [0, 0, 0] }],
      regions: [
        {
          name: REGION,
          positions: new Float32Array(0),
          triangles: new Uint32Array(0),
          inSketchProfile: true,
          startsReversed: false,
          laid: null,
        },
      ],
    },
  ],
  planes: [{ name: PLANE, frame: { origin: [0, 0, 5], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] } }],
  points: [],
  curves: [{ name: HELIX, polyline: new Float32Array(0), middle: [0, 0, 0], points: [] }],
  edgePieces: [],
});

function feature(name: number): Revived<FeatureView> {
  return {
    name,
    spec: { type: 'sketch', placement: { type: 'base', plane: 'Top' }, flip: false },
    suppressed: false,
    hidden: false,
    consumedBy: null,
    drivers: [],
    status: { type: 'ok' },
    warnings: [],
  };
}

const PART: Revived<PartView> = {
  features: [SKETCH, EXTRUDE_1, EXTRUDE_2, PLANE, HELIX].map(feature),
  rollback: 4,
  canUndo: false,
  canRedo: false,
  variables: [],
  appearance: { part: null, features: [], faces: [] },
};

function source(hover: number | null): HoverSource {
  return {
    hover,
    hoverReference: false,
    views: { ...EMPTY_VIEWS, Main: VIEW },
    part: PART,
    mode: MODEL_MODE,
    names: TABLE,
  };
}

/** The hover of the 3D view at an object, with no sketch open. */
function viewSource(hover: number | null): ViewHoverSource {
  return { ...source(hover), sketch: null };
}

/** An open sketch of `SKETCH` with one line entity. */
function openSketch(line: number): Revived<SketchView> {
  return {
    feature: SKETCH,
    space: 'planar',
    frame: { origin: [0, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] },
    points: [],
    origin: 99,
    entities: [
      {
        name: line,
        geometry: { type: 'circle', center: 99, radius: 1 },
        construction: false,
        defined: true,
        polylines: [new Float32Array(0)],
        derivation: null,
        copy: null,
        instance: null,
      },
    ],
    constraints: [],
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
}

describe('makersOf', () => {
  it('is a feature itself for a feature, and the owner for a numbered object', () => {
    expect([...makersOf(TABLE, EXTRUDE_1)]).toEqual([EXTRUDE_1]);
    expect([...makersOf(TABLE, LINE)]).toEqual([SKETCH]);
  });

  it('follows the creator but not the sources', () => {
    expect([...makersOf(TABLE, SIDE)]).toEqual([EXTRUDE_1]);
    expect([...makersOf(TABLE, REGION)]).toEqual([SKETCH]);
  });

  it('follows faces, objects around, parts, the base and the feature of a link', () => {
    expect([...makersOf(TABLE, EDGE)]).toEqual([EXTRUDE_1]);
    expect([...makersOf(TABLE, VERTEX)]).toEqual([EXTRUDE_1]);
    expect([...makersOf(TABLE, MERGED)]).toEqual([EXTRUDE_1]);
    expect(new Set(makersOf(TABLE, SHARED_EDGE))).toEqual(new Set([EXTRUDE_1, EXTRUDE_2]));
    expect(new Set(makersOf(TABLE, LINKED))).toEqual(new Set([EXTRUDE_1, EXTRUDE_2]));
  });

  it('has none for a name missing from the table', () => {
    expect(makersOf(TABLE, UNKNOWN).size).toBe(0);
  });
});

describe('bodiesOf', () => {
  it('finds a body itself, the body of a face, and the bodies an edge or a vertex bounds', () => {
    expect([...bodiesOf(VIEW, BODY_2)]).toEqual([BODY_2]);
    expect([...bodiesOf(VIEW, END)]).toEqual([BODY_1]);
    expect([...bodiesOf(VIEW, VERTEX)]).toEqual([BODY_1]);
    expect(new Set(bodiesOf(VIEW, SHARED_EDGE))).toEqual(new Set([BODY_1, BODY_2]));
  });

  it('finds none for anything else', () => {
    expect(bodiesOf(VIEW, EXTRUDE_1).size).toBe(0);
    expect(bodiesOf(VIEW, LINE).size).toBe(0);
    expect(bodiesOf(VIEW, SKETCH_POINT).size).toBe(0);
    expect(bodiesOf(VIEW, UNKNOWN).size).toBe(0);
  });
});

describe('hoveredObjects', () => {
  it('is nothing without a hover, and an object of the model as itself', () => {
    expect(hoveredObjects(viewSource(null))).toEqual([]);
    expect(hoveredObjects(viewSource(EDGE))).toEqual([EDGE]);
  });

  it('is the faces of a body', () => {
    expect(hoveredObjects(viewSource(BODY_1))).toEqual([SIDE, END]);
  });

  it('is the faces a feature made, and the curves and regions of a sketch', () => {
    expect(hoveredObjects(viewSource(EXTRUDE_1))).toEqual([SIDE, END]);
    expect(hoveredObjects(viewSource(EXTRUDE_2))).toEqual([OTHER_SIDE]);
    expect(hoveredObjects(viewSource(SKETCH))).toEqual([LINE, REGION]);
  });

  it('is nothing for an object of the open sketch, which the sketch draws as it is now', () => {
    const open = { ...viewSource(LINE), sketch: openSketch(LINE) };
    expect(hoveredObjects(open)).toEqual([]);
    expect(hoveredObjects({ ...open, hover: EDGE })).toEqual([EDGE]);
  });

  it('is the construction plane of a plane feature, which carries its name', () => {
    expect(hoveredObjects(viewSource(PLANE))).toEqual([PLANE]);
  });

  it('is the construction curve of a helix, which carries its name', () => {
    expect(hoveredObjects(viewSource(HELIX))).toEqual([HELIX]);
  });
});

describe('hoveredRows', () => {
  it('is nothing without a hover', () => {
    expect(hoveredRows(source(null)).size).toBe(0);
  });

  it('is the features that made the object and the bodies it belongs to', () => {
    expect(hoveredRows(source(SIDE))).toEqual(new Set([EXTRUDE_1, BODY_1]));
    expect(hoveredRows(source(SHARED_EDGE))).toEqual(new Set([EXTRUDE_1, EXTRUDE_2, BODY_1, BODY_2]));
    expect(hoveredRows(source(LINE))).toEqual(new Set([SKETCH]));
  });

  it('is a hovered feature or body itself', () => {
    expect(hoveredRows(source(EXTRUDE_2))).toEqual(new Set([EXTRUDE_2]));
    expect(hoveredRows(source(BODY_2))).toEqual(new Set([BODY_2]));
    // A body named by the feature that created it lights that feature up as well.
    expect(hoveredRows(source(BODY_1))).toEqual(new Set([EXTRUDE_1, BODY_1]));
  });
});
