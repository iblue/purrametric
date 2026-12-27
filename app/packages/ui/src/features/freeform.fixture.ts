// A net of a Freeform for tests: 6 × 6 control points 10 mm apart in the plane z = 0, i along y and j along x, the
// control point (i, j) at (10·j, 10·i, 0), with an edge along each side. As the kernel reports it, the edge 11 lies on
// side 0 (the column 0) and is held with G2, so that three columns are bound; the edge 12 on side 1 (the last row) with
// G0, which binds that row; the edges 13 on side 2 and 14 on side 3 are open and free.
import type { ContinuityLevel, FreeformCutView, Revived } from '@purrametric/protocol';

import type { EdgeChoice, EdgeView, FaceNet, FreeformReport } from './freeform';

/** The control points along each direction of the net. */
export const NET_SIDE = 6;

/** The distance of neighbouring control points, in mm. */
export const NET_STEP = 10;

/** The node of the control point (i, j). */
export function nodeAt(i: number, j: number): number {
  return i * NET_SIDE + j;
}

/** An edge on side `side` with its default `used`, held with it. */
export function edgeView(edge: number, side: number, used: ContinuityLevel | null): EdgeView {
  return { edge, default: used, used, target: null, side, joint: null, missed: [] };
}

/** The frame of the surface everywhere: along U the world's y, across it against x, the normal up. */
export const SURFACE_AXES: FaceNet['frames'][number] = [
  [0, 1, 0],
  [-1, 0, 0],
  [0, 0, 1],
];

/** The axes of the rows everywhere: along U the world's y, along V its x, the normal up. */
export const ROW_AXES: FaceNet['rows'][number] = [
  [0, 1, 0],
  [1, 0, 0],
  [0, 0, 1],
];

/** The nodes of the net, the control point (i, j) raised by `height(i, j)`. */
export function netNodes(height: (i: number, j: number) => number = () => 0): FaceNet['nodes'] {
  return Array.from({ length: NET_SIDE * NET_SIDE }, (_, node) => {
    const [i, j] = [Math.floor(node / NET_SIDE), node % NET_SIDE];
    return [NET_STEP * j, NET_STEP * i, height(i, j)];
  });
}

/** The net of the face 7. */
export const NET: FaceNet = {
  face: 7,
  editedAs: 7,
  direction: 11,
  degree: [NET_SIDE - 1, NET_SIDE - 1],
  spans: [1, 1],
  baseDeviation: 0,
  counts: [NET_SIDE, NET_SIDE],
  nodes: netNodes(),
  base: netNodes(),
  bound: netNodes().map((_, node) => node % NET_SIDE <= 2 || node >= nodeAt(NET_SIDE - 1, 0)),
  frames: netNodes().map(() => SURFACE_AXES),
  rows: netNodes().map(() => ROW_AXES),
  edges: [edgeView(11, 0, 'G2'), edgeView(12, 1, 'G0'), edgeView(13, 2, null), edgeView(14, 3, null)],
  entries: [],
  layer: null,
  strokeKept: null,
  own: null,
  deviation: 0,
  deviationAt: [0, 0, 0],
  needles: [],
};

/** The edges of the face with their conditions, which the kernel gives also where it cannot build the net. */
export const EDGE_CHOICES: readonly EdgeChoice[] = NET.edges.map(({ edge, default: byDefault, used, side }) => ({
  edge,
  default: byDefault,
  used,
  side,
}));

/** The report of the one face. */
export const REPORT: FreeformReport = { faces: [NET], cuts: [] };

/** The smooth cut `name` of the face `face`, from the vertex named one more. */
export function cutView(face: number, name: number): Revived<FreeformCutView> {
  return { face, edge: name, vertices: [name + 1], angle: null, sharp: false };
}

/** The report where the face 7 is split along the edge 30 into the pieces 20 and 21, which take no edits. */
export const SPLIT_REPORT: FreeformReport = {
  faces: [
    { ...NET, face: 20, editedAs: null },
    { ...NET, face: 21, editedAs: null },
  ],
  cuts: [cutView(7, 30)],
};
