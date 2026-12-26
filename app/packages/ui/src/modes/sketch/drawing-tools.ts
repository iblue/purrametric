// The tools that draw: line (as a chain), rectangle (from two corners, or from its centre), straight slot, circle,
// ellipse, arc (from its centre, through three points, or continuing a curve along its tangent), conic, spline through
// fit points or by control points, text, and point.
// Each collects clicks and says which batch a click at the pointer would send: the points the snaps stand for, the
// entity or the shape the kernel constructs from them, and the relations the snaps implied. The kernel previews that
// batch at every position of the pointer and applies it on the last click, so that what the tool shows is what it
// creates; only the rubber bands between clicks are the tool's own.
import type { NameId } from '@purrametric/protocol';
import { named, type Ref, resolveRef, SketchBatch, type SketchPosition, turned } from '@purrametric/store';
import { vec3 } from '@purrametric/viewer/api';

import { leavingCurves, leavingInSpace, type LeavingInSpace, leavingPoint, type Leaving } from './guides';
import { inSketch, type Planar, signedAngle } from './planar';
import {
  CLOSED_CONTROL_POINTS,
  CLOSED_SPLINE_POINTS,
  controlPointDegree,
  mostControlPoints,
  OPEN_SPLINE_POINTS,
  seenOf,
  selectedText,
} from './sketch-model';
import type { OpConstraint, OpGeometry, OpShape, Seen, SketchLookup } from './sketch-model';
import {
  excludingPointOf,
  excludingPointsOf,
  heldBy,
  NOTHING_EXCLUDED,
  offeredCurves,
  type Snap,
  type SnapScope,
  WHOLE_SCOPE,
} from './snap';
import { alongPlane, normalOf, type PlaneAxes } from './space';
import {
  NO_PREVIEW,
  pointRef,
  samePosition,
  send,
  type SketchTool,
  type SketchToolId,
  type ToolContext,
  type ToolEffect,
  type ToolEvent,
  type ToolInput,
  type ToolPreview,
  type LineOrigin,
  type ToolStep,
} from './tools';

/** Only existing points as targets. */
const ONLY_POINTS: SnapScope = { kind: 'points' };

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
  /**
   * Every start of the chain so far, in order, `start` among them: where the chain goes on from when a segment was
   * refused or undone, and again when it was redone.
   */
  readonly chain: readonly LineStart[];
}

const NO_CHAIN: LineState = { start: null, chain: [] };

/** The state of a chain that goes on from the last of its starts. */
function chainOf(chain: readonly LineStart[]): LineState {
  return { start: chain.at(-1) ?? null, chain };
}

/** The starts of a chain up to the one it goes on from. */
function chainToStart({ start, chain }: LineState): readonly LineStart[] {
  return start === null ? [] : chain.slice(0, chain.indexOf(start) + 1);
}

/**
 * A start of a chain as the sketch holds it now: a point where it lies now, a snap as far as its objects are there; none
 * for a point the sketch no longer holds.
 */
function heldStart(start: LineStart, lookup: SketchLookup): LineStart | null {
  if (start.kind === 'snap') {
    return { kind: 'snap', snap: heldBy(lookup, start.snap) };
  }
  const seen = seenOf(start.ref);
  // A point the batch in flight creates, or one of the model, lies where it was placed.
  const position = seen === null || lookup.outside(seen.name) ? start.position : lookup.seenPosition(seen);
  return position && { ...start, position };
}

/** The existing point a line starts at, as found on its turn, if it starts at one whose name is known already. */
function startPoint(start: LineStart): Seen | null {
  if (start.kind === 'point') {
    return seenOf(start.ref);
  }
  const { target } = start.snap;
  return target.kind === 'point' ? { name: target.point, turn: target.turn } : null;
}

/**
 * The curves a line's start lies on by what it snapped to, as found on their turns; a point that exists tells it by its
 * constraints.
 */
function startCurves(start: LineStart): readonly Seen[] {
  if (start.kind !== 'snap') {
    return [];
  }
  const { target } = start.snap;
  switch (target.kind) {
    case 'curve':
      return [{ name: target.curve, turn: target.turn }];
    case 'midpoint':
      return [{ name: target.line, turn: target.turn }];
    case 'offered':
      return offeredCurves(target.offered, target.turn);
    case 'point':
    case 'placed':
    case 'free':
      return [];
  }
}

/** What a line starts on. */
function lineOrigin(start: LineStart): LineOrigin {
  return { point: startPoint(start), curves: startCurves(start) };
}

/** The position a line starts at. */
function startPosition(start: LineStart): SketchPosition {
  return start.kind === 'snap' ? start.snap.position : start.position;
}

/**
 * The relations of a new line that its end snap implies: of how it lies from its start (`HorizontalLine`, `VerticalLine`,
 * in a 3D sketch `DepthLine`, `Parallel`, `Perpendicular`, `Tangent`), and of what its end is on (`Tangent` at a tangent
 * point; at a foot `Perpendicular`, or on a circle or arc its centre on the line, which runs through it); each with the
 * object as found on its turn.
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
    case 'depth':
      constrain({ type: 'depthLine', line });
      break;
    case 'parallel':
    case 'perpendicular':
      constrain({ type: inference.kind, lineA: line, lineB: turned(named(inference.curve), inference.turn) });
      break;
    case 'tangent':
      constrain({ type: 'tangent', curveA: line, curveB: turned(named(inference.curve), inference.turn) });
      break;
    case 'angle':
    case undefined:
      break;
  }
  if (target.kind !== 'offered') {
    return;
  }
  const { offered, turn } = target;
  if (offered.type === 'tangent') {
    constrain({ type: 'tangent', curveA: line, curveB: turned(named(offered.curve), turn) });
  } else if (offered.type === 'foot' && offered.round) {
    constrain({
      type: 'pointOnCurve',
      point: turned({ type: 'pointOf', curve: offered.curve, role: 'center' }, turn),
      curve: line,
    });
  } else if (offered.type === 'foot') {
    constrain({ type: 'perpendicular', lineA: line, lineB: turned(named(offered.curve), turn) });
  }
}

/**
 * Lines as a chain: every click ends a segment and starts the next at its end. The chain ends where a segment ends on
 * something that exists (a closed outline, a curve, an edge of the model), on a double click, Enter or Escape. How a
 * segment lies from its start and what its end snapped to give it its relations (see `lineRelations`). Where the kernel
 * refuses a segment or the user undoes it, the chain goes on from where that segment started.
 */
export const LINE_TOOL: SketchTool<LineState> = {
  id: 'line',
  initial: () => NO_CHAIN,
  handle(state, event, context) {
    switch (event.type) {
      case 'escape':
        return escape(state.start !== null, NO_CHAIN);
      case 'enter':
      case 'doubleClick':
        return stay(NO_CHAIN);
      case 'refused':
        // The segment refused ended the chain, or its end was to start the next one.
        return stay(chainOf(state.start === null ? state.chain : chainToStart(state).slice(0, -1)));
      case 'applied': {
        const start = state.start;
        if (start?.kind !== 'point') {
          return stay(state);
        }
        const ref = resolveRef(start.ref, event.created);
        return stay(ref ? chainOf([...chainToStart(state).slice(0, -1), { ...start, ref }]) : NO_CHAIN);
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
      return stay(chainOf([{ kind: 'snap', snap: snapped }]));
    }
    if (context.sameClick(startPosition(state.start), snapped.position)) {
      return stay(state);
    }
    const batch = new SketchBatch();
    const start = state.start.kind === 'snap' ? pointRef(state.start.snap, batch) : state.start.ref;
    const end = pointRef(snapped, batch);
    const line = addEntity(batch, { type: 'line', start, end }, context);
    lineRelations(line, snapped, batch);
    const closes = snapped.target.kind !== 'free';
    const next: LineStart = { kind: 'point', ref: end, position: snapped.position };
    return {
      state: closes ? { start: null, chain: chainToStart(state) } : chainOf([...chainToStart(state), next]),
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
  lineFrom: ({ start }) => (start ? lineOrigin(start) : null),
  revised(state, lookup) {
    if (state.start === null) {
      return NO_CHAIN;
    }
    // The starts the sketch does not hold now stay in the chain: a redo brings them back.
    const chain = state.chain.map((start) => ({ start, held: heldStart(start, lookup) }));
    const last = chain.findLast(({ held }) => held !== null);
    return { start: last?.held ?? null, chain: chain.map(({ start, held }) => held ?? start) };
  },
  // Every start after the first is the end of a segment, which the undo of the sketch takes back.
  back: ({ start, chain }) => (start !== null && chain.length === 1 ? NO_CHAIN : null),
};

/** The clicks a tool collected, in order. */
export type Clicks = readonly Snap[];

/** Whether a position repeats the last click (see `ToolContext.sameClick`). */
function repeats(clicks: Clicks, position: SketchPosition, context: ToolContext): boolean {
  const last = clicks.at(-1);
  return last !== undefined && context.sameClick(last.position, position);
}

/** The clicks as far as the sketch still holds what they snapped to (see `heldBy`). */
function heldClicks(clicks: Clicks, lookup: SketchLookup): Clicks {
  return clicks.map((click) => heldBy(lookup, click));
}

/** The clicks without the last one, or null without any (see `SketchTool.back`). */
function withoutLast(clicks: Clicks): Clicks | null {
  return clicks.length > 0 ? clicks.slice(0, -1) : null;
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
    /**
     * Whether the last click only sets a value of the shape (a radius, a width, a bulge), no point of it: then nothing
     * but an existing point means anything to it, and none of the points the shape is built on, where it has no size.
     */
    readonly lastSetsValue?: boolean;
    /** See `SketchTool.lineFrom`. */
    readonly lineFrom?: (clicks: Clicks) => LineOrigin | null;
  } = {},
): SketchTool<Clicks> {
  const complete = (clicks: Clicks): clicks is C => clicks.length === given;
  const draft = (clicks: Clicks, cursor: Snap, context: ToolContext) =>
    complete(clicks) && !repeats(clicks, cursor.position, context) ? shape(clicks, cursor, context) : null;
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
      if (event.type !== 'down' || !snapped || repeats(state, snapped.position, context)) {
        return stay(state);
      }
      const batch = draft(state, snapped, context);
      return batch ? { state, effects: [send(batch)] } : stay([...state, snapped]);
    },
    draft,
    preview: (state, cursor) => (cursor && view.preview?.(state, cursor)) ?? NO_PREVIEW,
    anchor: (state) => view.anchor?.(state) ?? null,
    held: (state) => state.at(-1)?.position ?? null,
    snapScope: (state) => (view.lastSetsValue && complete(state) ? ONLY_POINTS : WHOLE_SCOPE),
    lineFrom: (state) => view.lineFrom?.(state) ?? null,
    excluded: (state) => (view.lastSetsValue && complete(state) ? excludingPointsOf(state) : NOTHING_EXCLUDED),
    revised: heldClicks,
    back: withoutLast,
  };
}

/** The segment from the only click so far to the pointer. */
function rubberBand(clicks: Clicks, cursor: Snap): ToolPreview {
  const [first] = clicks;
  return first && clicks.length === 1 ? { ...NO_PREVIEW, segments: [[first.position, cursor.position]] } : NO_PREVIEW;
}

/** The chord from the only click so far, which snaps like a line drawn from there. */
function chordFrom(clicks: Clicks): LineOrigin | null {
  const [first] = clicks;
  return first && clicks.length === 1 ? lineOrigin({ kind: 'snap', snap: first }) : null;
}

/** The anchor of a tool that aligns its second click with its first. */
function firstClick(clicks: Clicks): SketchPosition | null {
  return clicks.length === 1 ? (clicks[0]?.position ?? null) : null;
}

/** Adds a shape to a batch, as construction geometry if the context says so; its reference is its first entity. */
function addShape(batch: SketchBatch, shape: OpShape, context: ToolContext): Ref {
  return batch.add({ type: 'addShape', shape, construction: context.construction });
}

/** Keeps a point a click snapped to, as found on its turn, on the curve drawn through it: `PointOnCurve`. */
function onCurve({ target }: Snap, curve: Ref, batch: SketchBatch): void {
  if (target.kind === 'point') {
    const point = turned(named(target.point), target.turn);
    batch.add({ type: 'addConstraint', constraint: { type: 'pointOnCurve', point, curve } });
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
 * Keeps the second of two points of a shape on the horizontal or vertical of the first (`HorizontalPoints`,
 * `VerticalPoints`) if the click that placed it was inferred there.
 */
function keepOnAxis(first: Ref, second: Ref, { inference }: Snap, batch: SketchBatch): void {
  const types = { horizontal: 'horizontalPoints', vertical: 'verticalPoints', depth: 'depthPoints' } as const;
  if (inference?.kind === 'horizontal' || inference?.kind === 'vertical' || inference?.kind === 'depth') {
    batch.add({ type: 'addConstraint', constraint: { type: types[inference.kind], a: first, b: second } });
  }
}

/**
 * A straight slot from the centres of its ends and a point that sets its width (see `ShapeSpec`). A second centre
 * placed on the horizontal or vertical of the first stays there (see `keepOnAxis`).
 */
export const SLOT_TOOL = shapeTool<readonly [Snap, Snap]>(
  'slot',
  2,
  ([firstCentre, secondCentre], last, context) => {
    const batch = new SketchBatch();
    const first = pointRef(firstCentre, batch);
    const second = pointRef(secondCentre, batch);
    keepOnAxis(first, second, secondCentre, batch);
    addShape(batch, { type: 'slot', first, second, width: last.position }, context);
    return batch;
  },
  { preview: rubberBand, anchor: firstClick, lastSetsValue: true },
);

/**
 * A regular polygon from its centre and a corner, with the number of sides of the page of the tool (see `ShapeSpec`). A
 * corner placed on the horizontal or vertical of the centre stays there (see `keepOnAxis`).
 */
export const POLYGON_TOOL = shapeTool<readonly [Snap]>(
  'polygon',
  1,
  ([middle], last, context) => {
    const batch = new SketchBatch();
    const center = pointRef(middle, batch);
    const corner = pointRef(last, batch);
    keepOnAxis(center, corner, last, batch);
    addShape(batch, { type: 'polygon', center, corner, sides: context.polygonSides }, context);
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
  { preview: rubberBand, lastSetsValue: true },
);

/**
 * An ellipse from its centre, the end of one semi-axis, and a point that sets the length of the other one (see
 * `ShapeSpec`). The end of the semi-axis placed on the horizontal or vertical of the centre stays there (see
 * `keepOnAxis`).
 */
export const ELLIPSE_TOOL = shapeTool<readonly [Snap, Snap]>(
  'ellipse',
  2,
  ([middle, end], last, context) => {
    const batch = new SketchBatch();
    const center = pointRef(middle, batch);
    const major = pointRef(end, batch);
    keepOnAxis(center, major, end, batch);
    addShape(batch, { type: 'ellipse', center, major, width: last.position }, context);
    return batch;
  },
  { preview: rubberBand, anchor: firstClick, lastSetsValue: true },
);

/** The state of the arc tool: centre, start, and the angle swept by the pointer since the start. */
export interface ArcState {
  readonly center: Snap | null;
  readonly start: Snap | null;
  /** The angle swept in the plane of the last event, none before the first one after the start. */
  readonly swept: {
    /** The plane, by its normal: in a 3D sketch the user can take another one. */
    readonly normal: SketchPosition;
    /** The angle in radians, positive counterclockwise. */
    readonly angle: number;
    /** The direction from the centre to the pointer at the last event, in the coordinates of the plane. */
    readonly last: Planar;
  } | null;
}

const NO_ARC: ArcState = { center: null, start: null, swept: null };

/** The direction from a centre to a position, in the coordinates of a plane. */
function directionFrom(center: Snap, position: SketchPosition, plane: PlaneAxes): Planar {
  return alongPlane(plane, vec3.sub(position, center.position));
}

/**
 * The arc's state after the pointer moved to a position on `plane`: the sweep follows the pointer the short way round.
 * On another plane than before it begins anew from the start.
 */
function swept(state: ArcState, position: SketchPosition, plane: PlaneAxes): ArcState {
  const { center, start } = state;
  if (!center || !start) {
    return state;
  }
  const normal = normalOf(plane);
  const before =
    state.swept && samePosition(state.swept.normal, normal)
      ? state.swept
      : { angle: 0, last: directionFrom(center, start.position, plane) };
  const last = directionFrom(center, position, plane);
  return { ...state, swept: { normal, angle: before.angle + signedAngle(before.last, last), last } };
}

/** Whether a snap means more than a place: it stands for a point, or relates a point to something. */
function isRelated({ target, alignments, paths }: Snap): boolean {
  return target.kind !== 'free' || alignments.length > 0 || paths.some(({ straight }) => straight);
}

/** The batch of an arc to `cursor`; none before the pointer moved around the centre or after a full turn. */
function arcDraft(state: ArcState, cursor: Snap, context: ToolContext): SketchBatch | null {
  const sweep = swept(state, cursor.position, context.plane).swept?.angle ?? 0;
  if (!state.center || !state.start || sweep === 0 || Math.abs(sweep) >= 2 * Math.PI) {
    return null;
  }
  const batch = new SketchBatch();
  const center = pointRef(state.center, batch);
  const start = pointRef(state.start, batch);
  const end = isRelated(cursor) ? pointRef(cursor, batch) : null;
  const shape: OpShape = {
    type: 'centerArc',
    center,
    start,
    towards: cursor.position,
    end,
    counterclockwise: sweep > 0,
    normal: [...normalOf(context.plane)],
  };
  addShape(batch, shape, context);
  return batch;
}

/**
 * A circular arc from its centre, its start and its end (see `ShapeSpec`). The pointer's motion around the centre is
 * the gesture that decides the direction; the end lies on the circle through the start, and where that circle meets
 * what it snaps to (a point, a curve, the extension of a line) on that as well.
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
    const moved = swept(state, snapped.position, context.plane);
    if (event.type === 'move') {
      return stay(moved);
    }
    if (!state.center) {
      return stay({ ...NO_ARC, center: snapped });
    }
    if (!state.start) {
      if (context.sameClick(state.center.position, snapped.position)) {
        return stay(state);
      }
      return stay({ ...state, start: snapped, swept: null });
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
  held: ({ center }) => center?.position ?? null,
  excluded: ({ start }) => excludingPointOf(start),
  // With its centre and start placed its radius is fixed: its end can only lie on that circle.
  snapScope: ({ center, start }) =>
    center && start
      ? {
          kind: 'circle',
          center: center.position,
          radius: vec3.length(vec3.sub(start.position, center.position)),
        }
      : WHOLE_SCOPE,
  revised: (state, lookup) => ({
    ...state,
    center: state.center && heldBy(lookup, state.center),
    start: state.start && heldBy(lookup, state.start),
  }),
  back: ({ center, start }) => (start ? { ...NO_ARC, center } : center && NO_ARC),
};

/** The state of the tangent arc tool: where the arc starts and how it leaves there, once that is placed. */
export interface TangentArcState {
  readonly start: Snap | null;
  readonly leaving: LeavingInSpace | null;
}

const NO_TANGENT_ARC: TangentArcState = { start: null, leaving: null };

/**
 * How an arc leaves what a click snapped to, or none if that lies on no curve it could be tangent to. In a 3D sketch
 * it goes on only from the end of a line or an arc of the sketch: elsewhere on a curve nothing holds it tangent.
 */
function leavingFrom(start: Snap, context: ToolContext): LeavingInSpace | null {
  if (context.lookup.sketch.space === 'spatial') {
    return start.target.kind === 'point' ? leavingInSpace(start.target.point, context.lookup) : null;
  }
  const leaving = leavingOnPlane(start, context);
  return leaving && { ...leaving, direction: inSketch(leaving.direction) };
}

/** `leavingFrom` in a planar sketch. */
function leavingOnPlane(start: Snap, context: ToolContext): Leaving | null {
  const { target, position } = start;
  if (target.kind === 'point') {
    return leavingPoint({ name: target.point, turn: target.turn }, context.lookup, context.outside);
  }
  // The centre of an edge lies on no curve; everything else names the curves it lies on.
  if (target.kind === 'offered' && target.offered.type === 'center') {
    return null;
  }
  return leavingCurves(startCurves({ kind: 'snap', snap: start }), position, context.lookup, context.outside);
}

/** The batch of a tangent arc to `cursor`; none before its start is placed or with its end on its start. */
function tangentArcDraft({ start, leaving }: TangentArcState, cursor: Snap, context: ToolContext): SketchBatch | null {
  if (!start || !leaving || context.sameClick(start.position, cursor.position)) {
    return null;
  }
  const chord = vec3.sub(cursor.position, start.position);
  const forward = leaving.fixed || vec3.dot(chord, leaving.direction) >= 0;
  const [x, y, z] = leaving.direction;
  const batch = new SketchBatch();
  const from = pointRef(start, batch);
  const to = pointRef(cursor, batch);
  const arc = addShape(
    batch,
    { type: 'tangentArc', start: from, end: to, tangent: forward ? [x, y, z] : [-x, -y, -z] },
    context,
  );
  const curveB = turned(named(leaving.curve), leaving.turn);
  batch.add({ type: 'addConstraint', constraint: { type: 'tangent', curveA: arc, curveB } });
  return batch;
}

/**
 * A circular arc that continues a curve: a click on the end of a line or an arc, or anywhere on a line, a circle or an
 * arc, starts it there; it leaves along the tangent there and ends at the next click, kept `Tangent` to the curve. From
 * the end of a curve it runs on away from the curve, wherever its end lies; from the middle of a curve the pointer
 * chooses the way. A click on nothing that has a tangent starts nothing.
 */
export const TANGENT_ARC_TOOL: SketchTool<TangentArcState> = {
  id: 'tangentArc',
  initial: () => NO_TANGENT_ARC,
  handle(state, event, context) {
    if (event.type === 'escape') {
      return escape(state.start !== null, NO_TANGENT_ARC);
    }
    if (event.type === 'applied') {
      return stay(NO_TANGENT_ARC);
    }
    const snapped = snapOf(event);
    if (event.type !== 'down' || !snapped) {
      return stay(state);
    }
    if (!state.start) {
      const leaving = leavingFrom(snapped, context);
      return stay(leaving ? { start: snapped, leaving } : state);
    }
    const batch = tangentArcDraft(state, snapped, context);
    return batch ? { state, effects: [send(batch)] } : stay(state);
  },
  draft: tangentArcDraft,
  preview: () => NO_PREVIEW,
  anchor: () => null,
  held: ({ start }) => start?.position ?? null,
  excluded: ({ start }) => excludingPointOf(start),
  // Without the curve it continues it starts nowhere.
  revised: (state, lookup) =>
    state.start && state.leaving && (lookup.entity(state.leaving.curve) ?? lookup.outside(state.leaving.curve))
      ? { ...state, start: heldBy(lookup, state.start) }
      : NO_TANGENT_ARC,
  back: ({ start }) => start && NO_TANGENT_ARC,
};

/**
 * A circular arc through three points: its start, its end, and a third point that sets its bulge (see `ShapeSpec`). A
 * third point snapped to a point of the sketch gets `PointOnCurve`. Between start and end the chord is drawn like a line
 * and snaps like one (tangent, perpendicular, parallel). The chord is no entity a relation could name: this places the
 * end, and only the relations of the end itself (`PointOnCurve` on what it snapped to) stay.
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
  {
    preview: rubberBand,
    anchor: firstClick,
    lastSetsValue: true,
    lineFrom: chordFrom,
  },
);

/**
 * A conic from its start, its end, its apex, where the tangents at both ends meet, and a point that sets how full it is
 * (see `ShapeSpec`). As with an arc through three points a last point snapped to a point of the sketch gets
 * `PointOnCurve`, and the chord snaps like a line. From the second click on the tool draws the two tangents, also where
 * the pointer sets no conic: below the chord and beyond the apex.
 */
export const CONIC_TOOL = shapeTool<readonly [Snap, Snap, Snap]>(
  'conic',
  3,
  ([first, second, third], last, context) => {
    const batch = new SketchBatch();
    const start = pointRef(first, batch);
    const end = pointRef(second, batch);
    const apex = pointRef(third, batch);
    onCurve(last, addShape(batch, { type: 'conic', start, end, apex, shoulder: last.position }, context), batch);
    return batch;
  },
  {
    preview: (clicks, cursor) => {
      const [start, end, apex = cursor] = clicks;
      return start && end
        ? { ...NO_PREVIEW, segments: [start, end].map(({ position }) => [position, apex.position] as const) }
        : rubberBand(clicks, cursor);
    },
    anchor: firstClick,
    lastSetsValue: true,
    lineFrom: chordFrom,
  },
);

/** What distinguishes the tools that draw a spline point by point: its kind of entity and how many points it takes. */
interface SplineKind {
  readonly id: SketchToolId;
  /** The fewest points of a closed spline of the kind: a click on the first point closes it only after as many. */
  readonly closedPoints: number;
  /** The most points a spline of the kind takes with the settings of the context. */
  mostPoints(context: ToolContext): number;
  /** The entity on its points, in their order, closed or open. */
  geometry(points: Ref[], closed: boolean, context: ToolContext): OpGeometry;
}

/** The spline through fit points, of as many as the user clicks, its ends natural when open. */
const THROUGH_POINTS: SplineKind = {
  id: 'spline',
  closedPoints: CLOSED_SPLINE_POINTS,
  mostPoints: () => Infinity,
  geometry: (points, closed) => ({
    type: 'interpolatingSpline',
    points,
    ends: closed ? { type: 'closed' } : { type: 'open', start: null, end: null },
    nodes: null,
  }),
};

/**
 * The spline by control points of the degree of the context, at most as its points allow (see `controlPointDegree`),
 * over uniform knots; of degree 1 or 2 it takes no more points than one span has (see `mostControlPoints`).
 */
const BY_CONTROL_POINTS: SplineKind = {
  id: 'controlPointSpline',
  closedPoints: CLOSED_CONTROL_POINTS,
  mostPoints: (context) => mostControlPoints(context.splineDegree),
  geometry: (points, closed, context) => ({
    type: 'controlPointSpline',
    points,
    degree: controlPointDegree(context.splineDegree, points.length),
    closed,
    knots: null,
  }),
};

/**
 * The batch of a spline of a kind on the clicks `points`, closed or open: a point per click (or the point it snapped
 * to), then the spline.
 */
function splineBatch(kind: SplineKind, points: Clicks, closed: boolean, context: ToolContext): SketchBatch {
  const batch = new SketchBatch();
  const refs = points.map((click) => pointRef(click, batch));
  addEntity(batch, kind.geometry(refs, closed, context), context);
  return batch;
}

/** The first point of the spline on `clicks` where a click on it closes the spline: once it has enough points. */
function closingPoint(kind: SplineKind, clicks: Clicks): SketchPosition | null {
  return clicks.length >= kind.closedPoints ? (clicks[0]?.position ?? null) : null;
}

/** Whether a click at `cursor` closes the spline on `clicks` (see `closingPoint`). */
function closesSpline(kind: SplineKind, clicks: Clicks, cursor: Snap): boolean {
  const first = closingPoint(kind, clicks);
  return first !== null && samePosition(first, cursor.position);
}

/**
 * A tool that draws a spline of a kind point by point: every click adds a point; a double click, Enter or Escape ends
 * it at the last one, as they end a chain of lines, the click that places the most points the kind takes ends it there,
 * and a click on the first point, which the pointer snaps to, closes it. What follows the pointer is never kept: with
 * fewer clicks than an open spline has points, Escape drops them and Enter or a double click waits for more; Escape
 * without clicks leaves the tool. The kernel previews the spline that would end at the pointer, as the kernel defines
 * the curve, and the one through the clicks alone while the pointer rests on the last of them or is outside the view;
 * the tool draws nothing of its own but the first click, on which the kernel has no spline to show yet.
 */
function splineTool(kind: SplineKind): SketchTool<Clicks> {
  // The batch that ends the spline on `clicks` at `cursor`: closed on the first point, else open with the cursor as its
  // last point; none before the first click or on the last one.
  const draft = (clicks: Clicks, cursor: Snap, context: ToolContext): SketchBatch | null => {
    if (clicks.length === 0 || repeats(clicks, cursor.position, context)) {
      return null;
    }
    return closesSpline(kind, clicks, cursor)
      ? splineBatch(kind, clicks, true, context)
      : splineBatch(kind, [...clicks, cursor], false, context);
  };
  // The batch that ends the spline on its clicks; none while they are too few for one.
  const ended = (clicks: Clicks, context: ToolContext): SketchBatch | null =>
    clicks.length >= OPEN_SPLINE_POINTS ? splineBatch(kind, clicks, false, context) : null;
  return {
    id: kind.id,
    initial: () => [],
    handle(state, event, context) {
      switch (event.type) {
        case 'escape': {
          const batch = ended(state, context);
          return batch ? { state, effects: [send(batch)] } : escape(state.length > 0, []);
        }
        case 'applied':
          return stay([]);
        case 'enter':
        case 'doubleClick': {
          const batch = ended(state, context);
          return batch ? { state, effects: [send(batch)] } : stay(state);
        }
        case 'refused':
        case 'move':
        case 'up':
        case 'candidates':
          return stay(state);
        case 'down':
          break;
      }
      const snapped = event.input.snap;
      if (!snapped || repeats(state, snapped.position, context)) {
        return stay(state);
      }
      const batch = draft(state, snapped, context);
      const clicks = [...state, snapped];
      const last = closesSpline(kind, state, snapped) || clicks.length >= kind.mostPoints(context);
      return batch && last ? { state, effects: [send(batch)] } : stay(clicks);
    },
    draft,
    ended,
    preview: (state) => ({ ...NO_PREVIEW, points: state.slice(0, 1).map(({ position }) => position) }),
    anchor: (state) => state.at(-1)?.position ?? null,
    placed: (state) => [closingPoint(kind, state)].filter((position) => position !== null),
    revised: heldClicks,
    back: withoutLast,
  };
}

/**
 * A spline through fit points (see `splineTool`). Its ends are natural: the kernel's spline takes end derivatives,
 * which this tool does not set.
 */
export const SPLINE_TOOL = splineTool(THROUGH_POINTS);

/**
 * A spline by control points (see `splineTool`), clamped to its first and its last point when open, periodic when
 * closed, of the degree of the page of the tool as far as its points allow: while it has few points its degree is
 * their number less one, and of degree 1 or 2 it ends with the point that completes its one span. A closed one has at
 * least four points, and so the degree 3 or more.
 */
export const CONTROL_POINT_SPLINE_TOOL = splineTool(BY_CONTROL_POINTS);

/** The batch of the text of the context that begins at `origin` (see `ShapeSpec`). */
function textBatch(origin: Snap, context: ToolContext): SketchBatch {
  const batch = new SketchBatch();
  addShape(batch, { type: 'text', origin: pointRef(origin, batch), ...context.text }, context);
  return batch;
}

/**
 * What a click of the text tool does: it places a text, or lets the user type the one under the pointer; nothing while
 * the batch of a text is on its way.
 */
type TextState = 'ready' | 'onText' | 'placing';

/** The text under the pointer, or none. */
function textUnder({ hit }: ToolInput, { lookup }: ToolContext): NameId | null {
  return hit?.kind === 'curve' ? (selectedText([hit.name], lookup)?.name ?? null) : null;
}

/**
 * A text: a click places it, upright, with the font and the height of the page of the tool, as the kernel previews it at
 * the pointer; then the user types its string. A click on a text lets the user type that one. While a text is selected,
 * a click elsewhere only ends that, so that it does not place another one.
 */
export const TEXT_TOOL: SketchTool<TextState> = {
  id: 'text',
  initial: () => 'ready',
  handle(state, event, context) {
    const selected = selectedText(context.selection, context.lookup);
    switch (event.type) {
      case 'escape':
        return selected
          ? { state, effects: [{ type: 'select', names: [], toggle: false }] }
          : { state, effects: [{ type: 'exitTool' }] };
      case 'applied': {
        // The text is the first object the last operation of its batch created.
        const text = event.created.at(-1)?.[0];
        const effects: ToolEffect[] = state === 'placing' && text !== undefined ? [{ type: 'editText', text }] : [];
        return { state: 'ready', effects };
      }
      case 'refused':
        return stay('ready');
      case 'move':
        return stay(state === 'placing' ? state : textUnder(event.input, context) === null ? 'ready' : 'onText');
      case 'up':
      case 'enter':
      case 'doubleClick':
      case 'candidates':
        return stay(state);
      case 'down':
        break;
    }
    const { snap } = event.input;
    const under = textUnder(event.input, context);
    if (under !== null) {
      return { state, effects: [{ type: 'editText', text: under }] };
    }
    if (selected) {
      return { state, effects: [{ type: 'select', names: [], toggle: false }] };
    }
    return snap ? { state: 'placing', effects: [send(textBatch(snap, context))] } : stay(state);
  },
  draft: (state, cursor, context) =>
    state === 'ready' && !selectedText(context.selection, context.lookup) ? textBatch(cursor, context) : null,
  preview: () => NO_PREVIEW,
  anchor: () => null,
  // Over a text the click takes the text.
  marksSnap: (state) => state !== 'onText',
};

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
