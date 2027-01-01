// The records of a cage for the GPU: a line segment with its own colour and width for each edge, a dot of the same
// kind for the vertex and for each ring that marks one of its tags, and the corner records of the triangles of each
// face with the normal of the triangle (flat shading). Pure functions of the cage; the buffers upload what they write.
import {
  CAGE_EDGE_BOUNDARY,
  CAGE_EDGE_CREASE,
  CAGE_EDGE_SEMI_SHARP,
  CAGE_EDGE_SMOOTH,
  CAGE_IMAGE,
} from '../cage-flags';
import { element } from '../bug';
import { polygonAreaVector } from '../math/polygon';
import type { CageModel } from '../scene/cage-model';
import { SLOT_VERTEX_SLOT, SLOT_VERTEX_STRIDE } from '../scene/view-geometry';
import { STYLED_SEGMENT_COLOR, STYLED_SEGMENT_STRIDE, STYLED_SEGMENT_WIDTH } from './gpu-buffers';
import {
  CAGE_BOUNDARY,
  CAGE_CREASE,
  CAGE_DOT_WIDTH,
  CAGE_EDGE_WIDTH,
  CAGE_IMAGE_OPACITY,
  CAGE_INFLUENCE,
  CAGE_INFLUENCED_DOT_WIDTH,
  CAGE_INFLUENCED_EDGE_WIDTH,
  CAGE_SEMI_SHARP,
  CAGE_STRONG_EDGE_WIDTH,
  CAGE_VERTEX_MARKS,
  type ViewColors,
} from './palette';
import { POOL_SLOTTED_CORNER_FLOATS } from './triangle-pool';

/** The floats of a position. */
const AXES = 3;

/** The corners of a triangle. */
const TRIANGLE_CORNERS = 3;

/** The floats of a styled segment record: see `STYLED_SEGMENT_STRIDE`. */
export const CAGE_SEGMENT_FLOATS = STYLED_SEGMENT_STRIDE;

/** The vertices of an edge. */
const EDGE_ENDS = 2;

/** The offset of the end of a segment record, and of the slot of its start. */
const SEGMENT_END = SLOT_VERTEX_STRIDE;
const SEGMENT_SLOT = SLOT_VERTEX_SLOT;

/** The records of the dots of a vertex: one for each ring of a tag (the outermost first) and the plain dot. */
export const CAGE_DOT_RECORDS = CAGE_VERTEX_MARKS.length + 1;

/** The record of an edge or of a dot: the segment from `from` to `to`, in the given slot, drawn in a colour and width. */
function writeSegment(
  out: Float32Array,
  at: number,
  from: number,
  to: number,
  positions: ArrayLike<number>,
  slot: number,
  color: readonly [number, number, number],
  alpha: number,
  width: number,
): void {
  for (let axis = 0; axis < AXES; axis++) {
    out[at + axis] = element(positions, from * AXES + axis);
    out[at + SEGMENT_END + axis] = element(positions, to * AXES + axis);
  }
  out[at + SEGMENT_SLOT] = slot;
  out[at + SEGMENT_END + SEGMENT_SLOT] = slot;
  out[at + STYLED_SEGMENT_COLOR] = color[0];
  out[at + STYLED_SEGMENT_COLOR + 1] = color[1];
  out[at + STYLED_SEGMENT_COLOR + 2] = color[2];
  out[at + STYLED_SEGMENT_COLOR + 3] = alpha;
  out[at + STYLED_SEGMENT_WIDTH] = width;
}

/** `a` for `t` = 0, `b` for `t` = 1, in between linearly. */
function mix(a: number, b: number, t: number): number {
  return a + (b - a) * t;
}

/** The colour that mixes two colours by `t`, without a new array. */
function mixColor(
  out: [number, number, number],
  a: readonly [number, number, number],
  b: readonly [number, number, number],
  t: number,
): readonly [number, number, number] {
  out[0] = mix(a[0], b[0], t);
  out[1] = mix(a[1], b[1], t);
  out[2] = mix(a[2], b[2], t);
  return out;
}

/** The colours of the lines and dots of a cage that follow the theme. */
export type CageColors = Pick<ViewColors, 'cageSmooth' | 'cageDot'>;

/** Working space for the colour of a semi-sharp edge, and of an edge or a dot under an influence. */
const TINT: [number, number, number] = [0, 0, 0];
const INFLUENCED: [number, number, number] = [0, 0, 0];

/**
 * Writes the record of an edge: its segment, in the slot `slot`, with the colour and width of its kind (a smooth edge
 * in the colour of smooth edges in `colors`, a semi-sharp one mixed from it towards the orange by its sharpness, a
 * crease and a boundary edge in theirs), both taken towards those of what moves with the selection by the mean influence
 * on its ends, dimmed if it is the image of a symmetry.
 *
 * # Preconditions
 * `out` holds a record of [`CAGE_SEGMENT_FLOATS`] floats from `at` on; `edge` is an edge of the model.
 *
 * # Cost
 * Constant, no allocation.
 */
export function writeEdgeRecord(
  model: CageModel,
  edge: number,
  slot: number,
  colors: CageColors,
  out: Float32Array,
  at: number,
): void {
  const kind = element(model.edgeKinds, edge);
  const sharpness = element(model.edgeSharpness, edge);
  let color: readonly [number, number, number] = colors.cageSmooth;
  let width = CAGE_EDGE_WIDTH;
  switch (kind) {
    case CAGE_EDGE_SMOOTH:
      break;
    case CAGE_EDGE_SEMI_SHARP:
      color = mixColor(TINT, colors.cageSmooth, CAGE_SEMI_SHARP, sharpness);
      width = mix(CAGE_EDGE_WIDTH, CAGE_STRONG_EDGE_WIDTH, sharpness);
      break;
    case CAGE_EDGE_CREASE:
      color = CAGE_CREASE;
      width = CAGE_STRONG_EDGE_WIDTH;
      break;
    case CAGE_EDGE_BOUNDARY:
      color = CAGE_BOUNDARY;
      width = CAGE_STRONG_EDGE_WIDTH;
      break;
  }
  const from = element(model.edgeVertices, edge * EDGE_ENDS);
  const to = element(model.edgeVertices, edge * EDGE_ENDS + 1);
  const influence = (element(model.vertexInfluence, from) + element(model.vertexInfluence, to)) / EDGE_ENDS;
  if (influence > 0) {
    color = mixColor(INFLUENCED, color, CAGE_INFLUENCE, influence);
    width = mix(width, CAGE_INFLUENCED_EDGE_WIDTH, influence);
  }
  const alpha = (element(model.edgeFlags, edge) & CAGE_IMAGE) === 0 ? 1 : CAGE_IMAGE_OPACITY;
  writeSegment(out, at, from, to, model.positions, slot, color, alpha, width);
}

/**
 * Writes the records of a vertex's dots, [`CAGE_DOT_RECORDS`] of them: for each tag a ring (a dot of its colour and
 * size, invisible where the vertex does not have the tag), from the largest to the smallest, and the plain dot last, in
 * the colour of dots in `colors`, so that each lies over the larger ones; the plain dot takes on the colour and the size
 * of what moves with the selection by the influence on the vertex, and a dimmed image dims them all.
 *
 * # Preconditions
 * `out` holds [`CAGE_DOT_RECORDS`] records of [`CAGE_SEGMENT_FLOATS`] floats from `at` on; `vertex` is a vertex of the
 * model.
 *
 * # Cost
 * Constant, no allocation.
 */
export function writeDotRecords(
  model: CageModel,
  vertex: number,
  slot: number,
  colors: CageColors,
  out: Float32Array,
  at: number,
): void {
  const flags = element(model.vertexFlags, vertex);
  const visible = (flags & CAGE_IMAGE) === 0 ? 1 : CAGE_IMAGE_OPACITY;
  CAGE_VERTEX_MARKS.forEach((mark, i) => {
    const alpha = (flags & mark.flag) === 0 ? 0 : visible;
    writeSegment(
      out,
      at + i * CAGE_SEGMENT_FLOATS,
      vertex,
      vertex,
      model.positions,
      slot,
      mark.color,
      alpha,
      mark.width,
    );
  });
  const last = CAGE_VERTEX_MARKS.length;
  const influence = element(model.vertexInfluence, vertex);
  writeSegment(
    out,
    at + last * CAGE_SEGMENT_FLOATS,
    vertex,
    vertex,
    model.positions,
    slot,
    mixColor(INFLUENCED, colors.cageDot, CAGE_INFLUENCE, influence),
    visible,
    mix(CAGE_DOT_WIDTH, CAGE_INFLUENCED_DOT_WIDTH, influence),
  );
}

/** The floats of a corner record of the faces: position, normal, slot. */
export const FACE_CORNER_FLOATS = POOL_SLOTTED_CORNER_FLOATS;

/** The normal of a face that has no area (and so no direction): up, so that it still has a normal to shade with. */
const FLAT_FACE_NORMAL: readonly [number, number, number] = [0, 0, 1];

/**
 * Writes the corner records of a face's triangles (three per triangle, in the order of the triangles of the model) for
 * flat shading: every corner of a triangle has the unit normal of that triangle, a triangle without area the normal of
 * the whole face (that of its mean plane), a face without area up. Returns the number of corners written.
 *
 * # Preconditions
 * `out` holds `3 · triangles` records of [`FACE_CORNER_FLOATS`] floats from `at` on; `face` is a face of the model.
 *
 * # Cost
 * O(t) for t triangles of the face, no allocation but the vectors of one triangle.
 */
export function writeFaceCorners(model: CageModel, face: number, slot: number, out: Float32Array, at: number): number {
  const first = element(model.triangleStart, face);
  const end = element(model.triangleStart, face + 1);
  const positions = model.positions;
  let written = at;
  for (let t = first; t < end; t++) {
    const corners = [
      element(model.triangles, t * TRIANGLE_CORNERS),
      element(model.triangles, t * TRIANGLE_CORNERS + 1),
      element(model.triangles, t * TRIANGLE_CORNERS + 2),
    ] as const;
    const [a, b, c] = corners;
    const e1x = element(positions, b * AXES) - element(positions, a * AXES);
    const e1y = element(positions, b * AXES + 1) - element(positions, a * AXES + 1);
    const e1z = element(positions, b * AXES + 2) - element(positions, a * AXES + 2);
    const e2x = element(positions, c * AXES) - element(positions, a * AXES);
    const e2y = element(positions, c * AXES + 1) - element(positions, a * AXES + 1);
    const e2z = element(positions, c * AXES + 2) - element(positions, a * AXES + 2);
    const nx = e1y * e2z - e1z * e2y;
    const ny = e1z * e2x - e1x * e2z;
    const nz = e1x * e2y - e1y * e2x;
    const size = Math.hypot(nx, ny, nz);
    const [ux, uy, uz] = size > 0 ? [nx / size, ny / size, nz / size] : faceNormal(model, face);
    for (const corner of corners) {
      out[written] = element(positions, corner * AXES);
      out[written + 1] = element(positions, corner * AXES + 1);
      out[written + 2] = element(positions, corner * AXES + 2);
      out[written + 3] = ux;
      out[written + 4] = uy;
      out[written + 5] = uz;
      out[written + 6] = slot;
      written += FACE_CORNER_FLOATS;
    }
  }
  return (written - at) / FACE_CORNER_FLOATS;
}

/** The unit normal of a whole face (that of its mean plane), or up for a face without area. */
function faceNormal(model: CageModel, face: number): readonly [number, number, number] {
  const area = polygonAreaVector(
    model.positions,
    model.faceCorners,
    element(model.faceOffsets, face),
    model.cornerCount(face),
  );
  const size = Math.hypot(area[0], area[1], area[2]);
  return size > 0 ? [area[0] / size, area[1] / size, area[2] / size] : FLAT_FACE_NORMAL;
}
