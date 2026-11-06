// The tools that draw: line (as a chain), rectangle (from two corners, or from its centre), straight slot, circle, arc
// (from its centre, or through three points) and point.
// Each collects clicks and says which batch a click at the pointer would send: the points the snaps stand for, the
// entity or the shape the kernel constructs from them, and the relations the snaps implied. The kernel previews that
// batch at every position of the pointer and applies it on the last click, so that what the tool shows is what it
// creates; only the rubber bands between clicks are the tool's own.
import type { NameId } from '@purrametric/protocol';
import { named, type Ref, resolveRef, SketchBatch, type SketchPosition } from '@purrametric/store';

import { onPlane, type Planar, signedAngle, sub, X_DIRECTION } from './planar';
import type { OpConstraint, OpGeometry, OpShape } from './sketch-model';
import type { Snap } from './snap';
import {
  NO_PREVIEW,
  pointRef,
  samePosition,
  send,
  type SketchTool,
  type SketchToolId,
  type ToolContext,
  type ToolEvent,
  type ToolPreview,
  type ToolStep,
} from './tools';

/** A step that changes nothing. */
function stay<S>(state: S): ToolStep<S> {
  return { state, effects: [] };
}

/** Escape: drop what was collected, or leave the tool if nothing was. */
function escape<S>(collecting: boolean, initial: S): ToolStep<S> {
  return collecting ? stay(initial) : { state: initial, effects: [{ type: 'exitTool' }] };
}

/** The snapped position of a pointer event, if it has one. */
function snapOf(event: ToolEvent): Snap | null {
  return event.type === 'down' || event.type === 'move' || event.type === 'up' || event.type === 'doubleClick'
    ? event.input.snap
    : null;
}

/** Adds an entity to a batch, as construction geometry if the context says so. */
function addEntity(batch: SketchBatch, geometry: OpGeometry, context: ToolContext): Ref {
  return batch.add({ type: 'addEntity', geometry, construction: context.construction });
}

/** Where the next segment of a line starts: a snap whose point the segment creates, or an existing point. */
export type LineStart =
  | { readonly kind: 'snap'; readonly snap: Snap }
  /**
   * A point that exists, or that the batch in flight creates (`ref` refers into it until `applied` names it).
   */
  | { readonly kind: 'point'; readonly ref: Ref; readonly position: SketchPosition };

/** The state of the line tool: the start of the next segment, if one is placed. */
export interface LineState {
  readonly start: LineStart | null;
}

/** The existing point a line starts at, if it starts at one whose name is known already. */
function startPoint(start: LineStart): NameId | null {
  if (start.kind === 'point') {
    return start.ref.type === 'name' ? start.ref.name : null;
  }
  return start.snap.target.kind === 'point' ? start.snap.target.point : null;
}

/** The position a line starts at. */
function startPosition(start: LineStart): SketchPosition {
  return start.kind === 'snap' ? start.snap.position : start.position;
}

/**
 * The relations of a new line that its end snap implies: of how it lies from its start (`HorizontalLine`, `VerticalLine`,
 * `Parallel`, `Perpendicular`, `Tangent`), and of what its end is on (`Tangent` at a tangent point; at a foot
 * `Perpendicular`, or on a circle or arc its centre on the line, which runs through it).
 */
function lineRelations(line: Ref, { inference, target }: Snap, batch: SketchBatch): void {
  const constrain = (constraint: OpConstraint) => batch.add({ type: 'addConstraint', constraint });
  switch (inference?.kind) {
    case 'horizontal':
      constrain({ type: 'horizontalLine', line });
      break;
    case 'vertical':
      constrain({ type: 'verticalLine', line });
      break;
    case 'parallel':
    case 'perpendicular':
      constrain({ type: inference.kind, lineA: line, lineB: named(inference.curve) });
      break;
    case 'tangent':
      constrain({ type: 'tangent', curveA: line, curveB: named(inference.curve) });
      break;
    case 'angle':
    case undefined:
      break;
  }
  if (target.kind !== 'offered') {
    return;
  }
  const { offered } = target;
  if (offered.type === 'tangent') {
    constrain({ type: 'tangent', curveA: line, curveB: named(offered.curve) });
  } else if (offered.type === 'foot' && offered.round) {
    constrain({
      type: 'pointOnCurve',
      point: { type: 'pointOf', curve: offered.curve, role: 'center' },
      curve: line,
    });
  } else if (offered.type === 'foot') {
    constrain({ type: 'perpendicular', lineA: line, lineB: named(offered.curve) });
  }
}

/**
 * Lines as a chain: every click ends a segment and starts the next at its end. The chain ends where a segment ends on
 * something that exists (a closed outline, a curve, an edge of the model), on a double click, Enter or Escape. How a
 * segment lies from its start and what its end snapped to give it its relations (see `lineRelations`).
 */
export const LINE_TOOL: SketchTool<LineState> = {
  id: 'line',
  initial: () => ({ start: null }),
  handle(state, event, context) {
    switch (event.type) {
      case 'escape':
        return escape(state.start !== null, { start: null });
      case 'enter':
      case 'doubleClick':
      case 'refused':
        return stay({ start: null });
      case 'applied': {
        const start = state.start;
        if (start?.kind !== 'point') {
          return stay(state);
        }
        const ref = resolveRef(start.ref, event.created);
        return stay({ start: ref ? { ...start, ref } : null });
      }
      case 'move':
      case 'up':
      case 'candidates':
        return stay(state);
      case 'down':
        break;
    }
    const snapped = event.input.snap;
    if (!snapped) {
      return stay(state);
    }
    if (!state.start) {
      return stay({ start: { kind: 'snap', snap: snapped } });
    }
    if (samePosition(startPosition(state.start), snapped.position)) {
      return stay(state);
    }
    const batch = new SketchBatch();
    const start = state.start.kind === 'snap' ? pointRef(state.start.snap, batch) : state.start.ref;
    const end = pointRef(snapped, batch);
    const line = addEntity(batch, { type: 'line', start, end }, context);
    lineRelations(line, snapped, batch);
    const closes = snapped.target.kind !== 'free';
    return {
      state: { start: closes ? null : { kind: 'point', ref: end, position: snapped.position } },
      effects: [send(batch)],
    };
  },
  preview(state, cursor) {
    if (!state.start || !cursor) {
      return NO_PREVIEW;
    }
    return { ...NO_PREVIEW, segments: [[startPosition(state.start), cursor.position]] };
  },
  anchor: (state) => (state.start ? startPosition(state.start) : null),
  lineFrom: ({ start }) => (start ? { point: startPoint(start) } : null),
};

/** The clicks a tool collected, in order. */
export type Clicks = readonly Snap[];

/** Whether a position repeats the last click: the same point, so nothing could be drawn between them. */
function repeats(clicks: Clicks, position: SketchPosition): boolean {
  const last = clicks.at(-1);
  return last !== undefined && samePosition(last.position, position);
}

/**
 * A tool that collects clicks and then has the kernel construct a shape.
 *
 * `shape` builds the batch of the clicks `C` and a last click. It is the tool's draft for every position of the
 * pointer, which the kernel previews, and what the last click sends. The tool drops its clicks when the kernel applied
 * the batch and keeps them when it refused it, so that the user can click again.
 */
function shapeTool<C extends Clicks>(
  id: SketchToolId,
  given: C['length'],
  shape: (clicks: C, last: Snap, context: ToolContext) => SketchBatch,
  view: {
    /** What the tool draws itself. */
    readonly preview?: (clicks: Clicks, cursor: Snap) => ToolPreview;
    /** See `SketchTool.anchor`. */
    readonly anchor?: (clicks: Clicks) => SketchPosition | null;
  } = {},
): SketchTool<Clicks> {
  const complete = (clicks: Clicks): clicks is C => clicks.length === given;
  const draft = (clicks: Clicks, cursor: Snap, context: ToolContext) =>
    complete(clicks) && !repeats(clicks, cursor.position) ? shape(clicks, cursor, context) : null;
  return {
    id,
    initial: () => [],
    handle(state, event, context) {
      if (event.type === 'escape') {
        return escape(state.length > 0, []);
      }
      if (event.type === 'applied') {
        return stay([]);
      }
      const snapped = snapOf(event);
      if (event.type !== 'down' || !snapped || repeats(state, snapped.position)) {
        return stay(state);
      }
      const batch = draft(state, snapped, context);
      return batch ? { state, effects: [send(batch)] } : stay([...state, snapped]);
    },
    draft,
    preview: (state, cursor) => (cursor && view.preview?.(state, cursor)) ?? NO_PREVIEW,
    anchor: (state) => view.anchor?.(state) ?? null,
  };
}

/** The segment from the only click so far to the pointer. */
function rubberBand(clicks: Clicks, cursor: Snap): ToolPreview {
  const [first] = clicks;
  return first && clicks.length === 1 ? { ...NO_PREVIEW, segments: [[first.position, cursor.position]] } : NO_PREVIEW;
}

/** The anchor of a tool that aligns its second click with its first. */
function firstClick(clicks: Clicks): SketchPosition | null {
  return clicks.length === 1 ? (clicks[0]?.position ?? null) : null;
}

/** Adds a shape to a batch, as construction geometry if the context says so; its reference is its first entity. */
function addShape(batch: SketchBatch, shape: OpShape, context: ToolContext): Ref {
  return batch.add({ type: 'addShape', shape, construction: context.construction });
}

/** Keeps a point a click snapped to on the curve drawn through it: `PointOnCurve`. */
function onCurve(snapped: Snap, curve: Ref, batch: SketchBatch): void {
  if (snapped.target.kind === 'point') {
    batch.add({
      type: 'addConstraint',
      constraint: { type: 'pointOnCurve', point: named(snapped.target.point), curve },
    });
  }
}

/** A rectangle from two opposite corners (see `ShapeSpec`). */
export const RECTANGLE_TOOL = shapeTool<readonly [Snap]>('rect', 1, ([corner], last, context) => {
  const batch = new SketchBatch();
  const first = pointRef(corner, batch);
  addShape(batch, { type: 'rectangle', first, opposite: pointRef(last, batch) }, context);
  return batch;
});

/** A rectangle from its centre and a corner (see `ShapeSpec`). */
export const CENTER_RECTANGLE_TOOL = shapeTool<readonly [Snap]>('centerRect', 1, ([middle], last, context) => {
  const batch = new SketchBatch();
  const center = pointRef(middle, batch);
  addShape(batch, { type: 'centerRectangle', center, corner: pointRef(last, batch) }, context);
  return batch;
});

/**
 * A straight slot from the centres of its ends and a point that sets its width (see `ShapeSpec`). A second centre
 * placed on the horizontal or vertical of the first gets `HorizontalPoints` or `VerticalPoints`.
 */
export const SLOT_TOOL = shapeTool<readonly [Snap, Snap]>(
  'slot',
  2,
  ([firstCentre, secondCentre], last, context) => {
    const batch = new SketchBatch();
    const first = pointRef(firstCentre, batch);
    const second = pointRef(secondCentre, batch);
    const { inference } = secondCentre;
    if (inference?.kind === 'horizontal' || inference?.kind === 'vertical') {
      const type = inference.kind === 'horizontal' ? 'horizontalPoints' : 'verticalPoints';
      batch.add({ type: 'addConstraint', constraint: { type, a: first, b: second } });
    }
    addShape(batch, { type: 'slot', first, second, width: last.position }, context);
    return batch;
  },
  { preview: rubberBand, anchor: firstClick },
);

/** A circle from its centre and a point on it; a point it was snapped to gets `PointOnCurve`. */
export const CIRCLE_TOOL = shapeTool<readonly [Snap]>(
  'circle',
  1,
  ([middle], last, context) => {
    const batch = new SketchBatch();
    const center = pointRef(middle, batch);
    onCurve(last, addShape(batch, { type: 'circle', center, on: last.position }, context), batch);
    return batch;
  },
  { preview: rubberBand },
);

/** The state of the arc tool: centre, start, and the angle swept by the pointer since the start. */
export interface ArcState {
  readonly center: Snap | null;
  readonly start: Snap | null;
  /** The swept angle in radians, positive counterclockwise. */
  readonly sweep: number;
  /** The direction from the centre to the pointer at the last event. */
  readonly last: Planar;
}

const NO_ARC: ArcState = { center: null, start: null, sweep: 0, last: X_DIRECTION };

/** The direction from a centre to a position. */
function directionFrom(center: Snap, position: SketchPosition): Planar {
  return sub(onPlane(position), onPlane(center.position));
}

/** The arc's state after the pointer moved to a position: the sweep follows the pointer the short way round. */
function swept(state: ArcState, position: SketchPosition): ArcState {
  if (!state.center || !state.start) {
    return state;
  }
  const direction = directionFrom(state.center, position);
  return { ...state, sweep: state.sweep + signedAngle(state.last, direction), last: direction };
}

/** The batch of an arc to `cursor`; none before the pointer moved around the centre or after a full turn. */
function arcDraft(state: ArcState, cursor: Snap, context: ToolContext): SketchBatch | null {
  const { sweep } = swept(state, cursor.position);
  if (!state.center || !state.start || sweep === 0 || Math.abs(sweep) >= 2 * Math.PI) {
    return null;
  }
  const batch = new SketchBatch();
  const center = pointRef(state.center, batch);
  const start = pointRef(state.start, batch);
  const end = cursor.target.kind === 'point' ? pointRef(cursor, batch) : null;
  const shape: OpShape = {
    type: 'centerArc',
    center,
    start,
    towards: cursor.position,
    end,
    counterclockwise: sweep > 0,
  };
  addShape(batch, shape, context);
  return batch;
}

/**
 * A circular arc from its centre, its start and its end (see `ShapeSpec`). The pointer's motion around the centre is
 * the gesture that decides the direction; the end lies on the circle through the start unless it snaps to a point.
 */
export const ARC_TOOL: SketchTool<ArcState> = {
  id: 'arc',
  initial: () => NO_ARC,
  handle(state, event, context) {
    if (event.type === 'escape') {
      return escape(state.center !== null, NO_ARC);
    }
    if (event.type === 'applied') {
      return stay(NO_ARC);
    }
    const snapped = snapOf(event);
    if (!snapped || (event.type !== 'down' && event.type !== 'move')) {
      return stay(state);
    }
    const moved = swept(state, snapped.position);
    if (event.type === 'move') {
      return stay(moved);
    }
    if (!state.center) {
      return stay({ ...NO_ARC, center: snapped });
    }
    if (!state.start) {
      if (samePosition(state.center.position, snapped.position)) {
        return stay(state);
      }
      return stay({ ...state, start: snapped, sweep: 0, last: directionFrom(state.center, snapped.position) });
    }
    const batch = arcDraft(moved, snapped, context);
    return { state: moved, effects: batch ? [send(batch)] : [] };
  },
  draft: arcDraft,
  preview(state, cursor) {
    if (!state.center || !cursor) {
      return NO_PREVIEW;
    }
    return { ...NO_PREVIEW, segments: [[state.center.position, (state.start ?? cursor).position]] };
  },
  anchor: () => null,
};

/**
 * A circular arc through three points: its start, its end, and a third point that sets its bulge (see `ShapeSpec`). A
 * third point snapped to a point of the sketch gets `PointOnCurve`.
 */
export const THREE_POINT_ARC_TOOL = shapeTool<readonly [Snap, Snap]>(
  'threePointArc',
  2,
  ([first, second], last, context) => {
    const batch = new SketchBatch();
    const start = pointRef(first, batch);
    const end = pointRef(second, batch);
    onCurve(last, addShape(batch, { type: 'arcThrough', start, end, through: last.position }, context), batch);
    return batch;
  },
  { preview: rubberBand, anchor: firstClick },
);

/** A point entity: a point that means something on its own, e.g. the centre of a hole. */
export const POINT_TOOL: SketchTool<null> = {
  id: 'point',
  initial: () => null,
  handle(state, event, context) {
    if (event.type === 'escape') {
      return { state, effects: [{ type: 'exitTool' }] };
    }
    const snapped = snapOf(event);
    if (event.type !== 'down' || !snapped) {
      return stay(state);
    }
    const batch = new SketchBatch();
    addEntity(batch, { type: 'point', point: pointRef(snapped, batch) }, context);
    return { state, effects: [send(batch)] };
  },
  preview: (_state, cursor) => (cursor ? { ...NO_PREVIEW, points: [cursor.position] } : NO_PREVIEW),
  anchor: () => null,
};
