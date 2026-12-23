// The chamfer tool of the sketcher: a click on a corner of two lines cuts it as the page measures it. The kernel
// previews the chamfer with its dimensions at the corner under the pointer.
import type { NameId, SketchChamferSpec } from '@purrametric/protocol';
import { named, SketchBatch } from '@purrametric/store';
import { vec3 } from '@purrametric/viewer/api';

import { cornerCurves, curveEnds, type SketchLookup } from './sketch-model';
import { NO_PREVIEW, pointUnder, send, type SketchTool, type ToolInput, type ToolStep } from './tools';

/** How a chamfer is measured: one distance for both lines, a distance on each, or a distance and an angle. */
export type ChamferWay = SketchChamferSpec['type'];

/**
 * What the page of the chamfer tool sets. Every number is kept while another way is chosen. The first distance and the
 * angle lie on the line of the corner nearer to the pointer, or on the other one if `swapped`.
 */
export interface ChamferOptions {
  readonly way: ChamferWay;
  /** The distance on the first line, or on both, in mm. */
  readonly first: number;
  /** The distance on the second line in mm. */
  readonly second: number;
  /** The angle between the first line and the chamfer in radians. */
  readonly angle: number;
  readonly swapped: boolean;
}

/**
 * The options until the user chooses others: the size a fillet has as well, on both lines, and for the angle that of an
 * equal chamfer of a right-angled corner.
 */
export const DEFAULT_CHAMFER: ChamferOptions = {
  way: 'equal',
  first: 2,
  second: 2,
  angle: Math.PI / 4,
  swapped: false,
};

/** The numbers of the chosen way, as the operation takes them. */
function chamferSize({ way, first, second, angle }: ChamferOptions): SketchChamferSpec {
  switch (way) {
    case 'equal':
      return { type: 'equal', distance: first };
    case 'distances':
      return { type: 'distances', first, second };
    case 'distanceAngle':
      return { type: 'distanceAngle', distance: first, angle };
  }
}

/** A corner of two lines under the pointer, with the line the pointer is nearer to first. */
export interface PointedCorner {
  readonly corner: NameId;
  readonly lines: readonly [NameId, NameId];
}

/** The state of the chamfer tool: the corner a click would cut, or none. */
export interface ChamferState {
  readonly pointed: PointedCorner | null;
}

/**
 * The corner of two lines under the pointer, as `cornerCurves` finds it, or the corner `before` the pointer is still on:
 * its own preview cuts the lines back, so that they end there no more. None for a corner with an arc, which takes no
 * chamfer. The nearer line is the one whose direction from the corner is closer to that of the pointer; at the corner
 * itself the first of the two.
 */
function cornerUnder(input: ToolInput, lookup: SketchLookup, before: PointedCorner | null): PointedCorner | null {
  const point = pointUnder(input);
  const curves = point && (cornerCurves(point.name, lookup) ?? (before?.corner === point.name ? before.lines : null));
  if (!point || !curves) {
    return null;
  }
  const corner = lookup.seenPosition(point);
  const directions = curves.map((name) => {
    const geometry = lookup.entity(name)?.geometry;
    const ends = geometry?.type === 'line' ? curveEnds(geometry) : null;
    if (!ends || !corner) {
      return null;
    }
    // The other end is the one farther from the corner, whether the line ends at it, beside it or is cut back.
    const away = ends
      .map((end) => lookup.seenPosition({ name: end, turn: point.turn }))
      .map((end) => (end ? vec3.sub(end, corner) : vec3.sub(corner, corner)));
    const far = away.reduce((a, b) => (vec3.length(a) < vec3.length(b) ? b : a));
    return vec3.scale(far, 1 / vec3.length(far));
  });
  const [a, b] = directions;
  if (!a || !b) {
    return null;
  }
  const pointer = input.position && corner ? vec3.sub(input.position, corner) : a;
  const [first, second] = curves;
  return {
    corner: point.name,
    lines: vec3.dot(pointer, b) > vec3.dot(pointer, a) ? [second, first] : [first, second],
  };
}

/** The batch that cuts the corner as the page measures it; none without a corner. */
function chamferBatch({ pointed }: ChamferState, options: ChamferOptions): SketchBatch | null {
  if (pointed === null) {
    return null;
  }
  const [nearer, other] = pointed.lines;
  const batch = new SketchBatch();
  batch.add({
    type: 'chamfer',
    corner: named(pointed.corner),
    first: named(options.swapped ? other : nearer),
    size: chamferSize(options),
  });
  return batch;
}

/**
 * Cuts the clicked corner of two lines as the page measures it. The kernel previews the chamfer at the corner under the
 * pointer and refuses one that does not fit.
 */
export const CHAMFER_TOOL: SketchTool<ChamferState> = {
  id: 'chamfer',
  initial: () => ({ pointed: null }),
  handle(state, event, context): ToolStep<ChamferState> {
    if (event.type === 'escape') {
      return { state, effects: [{ type: 'exitTool' }] };
    }
    if (event.type === 'applied') {
      // The corner is cut now: the point that stays there is none any more.
      return { state: { pointed: null }, effects: [] };
    }
    if (event.type !== 'down' && event.type !== 'move') {
      return { state, effects: [] };
    }
    const next = { pointed: cornerUnder(event.input, context.lookup, state.pointed) };
    const batch = event.type === 'down' ? chamferBatch(next, context.chamfer) : null;
    return { state: next, effects: batch ? [send(batch)] : [] };
  },
  draft: (state, _cursor, context) => chamferBatch(state, context.chamfer),
  preview: ({ pointed }, _cursor) => (pointed ? { ...NO_PREVIEW, picked: [pointed.corner] } : NO_PREVIEW),
  anchor: () => null,
  marksSnap: ({ pointed }) => pointed !== null,
};
