// The chamfer tool of the sketcher: a click on a corner of two lines cuts it as the page measures it. The kernel
// previews the chamfer with its dimensions at the corner under the pointer.
import type { NameId, SketchChamferSpec } from '@purrametric/protocol';
import { named, SketchBatch } from '@purrametric/store';

import { cornersToCut, cornerUnder, type PointedCorner } from './corner';
import { canBeCutBack, type SketchLookup } from './sketch-model';
import { NO_PREVIEW, send, type SketchTool, type ToolStep } from './tools';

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

/** The state of the chamfer tool: the corner of two lines under the pointer, or none. */
export interface ChamferState {
  readonly pointed: PointedCorner | null;
}

/**
 * Whether the chamfer tool can cut the corner of two curves, so that it is marked and previewed: two lines that can be
 * cut back. Along an arc the distance from the corner would be no length of it.
 */
function cuts(curves: readonly NameId[], lookup: SketchLookup): boolean {
  return curves.every((name) => lookup.entity(name)?.geometry.type === 'line') && canBeCutBack(curves, lookup);
}

/** The batch that cuts the corner as the page measures it. */
function chamferBatch({ corner, curves: [nearer, other] }: PointedCorner, options: ChamferOptions): SketchBatch {
  const batch = new SketchBatch();
  batch.add({
    type: 'chamfer',
    corner: named(corner),
    first: named(options.swapped ? other : nearer),
    size: chamferSize(options),
  });
  return batch;
}

/**
 * Cuts the clicked corner of two lines as the page measures it. The kernel previews the chamfer at the corner under the
 * pointer and refuses one that does not fit. A corner with another curve or with one taken from the model is not
 * marked; a click on it lets the kernel say why it stays.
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
    const pointed = cornerUnder(event.input, context.lookup, state.pointed);
    const effects = pointed && event.type === 'down' ? [send(chamferBatch(pointed, context.chamfer))] : [];
    return { state: { pointed: pointed && cuts(pointed.curves, context.lookup) ? pointed : null }, effects };
  },
  draft: ({ pointed }, _cursor, context) => pointed && chamferBatch(pointed, context.chamfer),
  preview: () => NO_PREVIEW,
  anchor: () => null,
  marksSnap: ({ pointed }) => pointed !== null,
  prefers: ({ pointed }, { lookup }) => cornersToCut(pointed, lookup, cuts),
  revised: () => ({ pointed: null }),
};
