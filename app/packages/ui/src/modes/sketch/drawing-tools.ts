// The tools that draw: line (as a chain), rectangle (from two corners, or from its centre), straight slot, circle, arc
// (from its centre, or through three points) and point.
// Each collects clicks, shows what it will create, and on the last click emits one batch that creates the points, the
// entity and the relations the snaps implied.
import { named, type Ref, resolveRef, SketchBatch, type SketchPosition } from '@purrametric/store';

import type { OpGeometry } from './sketch-model';
import type { Snap } from './snap';
import {
  freePoint,
  NO_PREVIEW,
  type PreviewArc,
  pointRef,
  samePosition,
  send,
  type SketchTool,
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

/** The position a line starts at. */
function startPosition(start: LineStart): SketchPosition {
  return start.kind === 'snap' ? start.snap.position : start.position;
}

/**
 * Lines as a chain: every click ends a segment and starts the next at its end. The chain ends on an existing point
 * (a closed outline), on a double click, Enter or Escape. A segment drawn along the horizontal or vertical through
 * its start gets `HorizontalLine` or `VerticalLine`.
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
    if (snapped.inference) {
      const type = snapped.inference === 'horizontal' ? 'horizontalLine' : 'verticalLine';
      batch.add({ type: 'addConstraint', constraint: { type, line } });
    }
    const closes = snapped.target.kind === 'point';
    return {
      state: { start: closes ? null : { kind: 'point', ref: end, position: snapped.position } },
      effects: [send(batch)],
    };
  },
  preview(state, cursor) {
    if (!state.start || !cursor) {
      return NO_PREVIEW;
    }
    return {
      ...NO_PREVIEW,
      segments: [[startPosition(state.start), cursor.position]],
      inference: cursor.inference && { kind: cursor.inference, at: cursor.position },
    };
  },
  anchor: (state) => (state.start ? startPosition(state.start) : null),
};

/** The distance of two positions in the sketch's plane. */
function distance(a: SketchPosition, b: SketchPosition): number {
  return Math.hypot(b[0] - a[0], b[1] - a[1]);
}

/** The state of the rectangle tool: the first corner, if placed. */
export interface CornerState {
  readonly corner: Snap | null;
}

/** The four corners of a rectangle from two opposite ones, in order around it. */
type Corners = readonly [SketchPosition, SketchPosition, SketchPosition, SketchPosition];

function corners(a: SketchPosition, c: SketchPosition): Corners {
  return [a, [c[0], a[1], 0], c, [a[0], c[1], 0]];
}

/** Whether two opposite corners span a rectangle: they differ in x and in y. */
function spansRectangle(a: SketchPosition, c: SketchPosition): boolean {
  return a[0] !== c[0] && a[1] !== c[1];
}

/** The four sides of a rectangle, for the preview. */
function rectangleSegments([a, b, c, d]: Corners): (readonly [SketchPosition, SketchPosition])[] {
  return [
    [a, b],
    [b, c],
    [c, d],
    [d, a],
  ];
}

/**
 * Adds the four sides of a rectangle on four points to a batch, the two from `a` to `b` and from `c` to `d` with
 * `HorizontalLine`, the other two with `VerticalLine`.
 *
 * # Preconditions
 * The points are the corners in order around the rectangle, `a` and `b` on one horizontal.
 */
function addRectangle(batch: SketchBatch, [a, b, c, d]: readonly [Ref, Ref, Ref, Ref], context: ToolContext): void {
  const sides = [
    [a, b, 'horizontalLine'],
    [b, c, 'verticalLine'],
    [c, d, 'horizontalLine'],
    [d, a, 'verticalLine'],
  ] as const;
  for (const [from, to, type] of sides) {
    const line = addEntity(batch, { type: 'line', start: from, end: to }, context);
    batch.add({ type: 'addConstraint', constraint: { type, line } });
  }
}

/**
 * A rectangle from two opposite corners: four lines on four shared points, the two along x with `HorizontalLine`,
 * the two along y with `VerticalLine`.
 */
export const RECTANGLE_TOOL: SketchTool<CornerState> = {
  id: 'rect',
  initial: () => ({ corner: null }),
  handle(state, event, context) {
    if (event.type === 'escape') {
      return escape(state.corner !== null, { corner: null });
    }
    const snapped = snapOf(event);
    if (event.type !== 'down' || !snapped) {
      return stay(state);
    }
    if (!state.corner) {
      return stay({ corner: snapped });
    }
    if (!spansRectangle(state.corner.position, snapped.position)) {
      return stay(state);
    }
    const [, b, , d] = corners(state.corner.position, snapped.position);
    const batch = new SketchBatch();
    const pa = pointRef(state.corner, batch);
    const pb = freePoint(b, batch);
    const pc = pointRef(snapped, batch);
    const pd = freePoint(d, batch);
    addRectangle(batch, [pa, pb, pc, pd], context);
    return { state: { corner: null }, effects: [send(batch)] };
  },
  preview(state, cursor) {
    if (!state.corner || !cursor) {
      return NO_PREVIEW;
    }
    return { ...NO_PREVIEW, segments: rectangleSegments(corners(state.corner.position, cursor.position)) };
  },
  anchor: () => null,
};

/** The state of the tools that start at a centre (circle, centre rectangle): the centre, if placed. */
export interface CenterState {
  readonly center: Snap | null;
}

/** The corner opposite to `corner` of a rectangle around `center`. */
function oppositeCorner(center: SketchPosition, corner: SketchPosition): SketchPosition {
  return [2 * center[0] - corner[0], 2 * center[1] - corner[1], 0];
}

/**
 * A rectangle from its centre and a corner: the rectangle of the rectangle tool, with its two diagonals as
 * construction lines and the centre as `Midpoint` of the first diagonal. The second diagonal runs through the centre
 * because the diagonals of a rectangle halve each other; a `Midpoint` on it too would be redundant.
 */
export const CENTER_RECTANGLE_TOOL: SketchTool<CenterState> = {
  id: 'centerRect',
  initial: () => ({ center: null }),
  handle(state, event, context) {
    if (event.type === 'escape') {
      return escape(state.center !== null, { center: null });
    }
    const snapped = snapOf(event);
    if (event.type !== 'down' || !snapped) {
      return stay(state);
    }
    if (!state.center) {
      return stay({ center: snapped });
    }
    const a = oppositeCorner(state.center.position, snapped.position);
    if (!spansRectangle(a, snapped.position)) {
      return stay(state);
    }
    const [, b, , d] = corners(a, snapped.position);
    const batch = new SketchBatch();
    const pa = freePoint(a, batch);
    const pb = freePoint(b, batch);
    const pc = pointRef(snapped, batch);
    const pd = freePoint(d, batch);
    addRectangle(batch, [pa, pb, pc, pd], context);
    const diagonal = batch.add({
      type: 'addEntity',
      geometry: { type: 'line', start: pa, end: pc },
      construction: true,
    });
    batch.add({ type: 'addEntity', geometry: { type: 'line', start: pb, end: pd }, construction: true });
    const center = pointRef(state.center, batch);
    batch.add({ type: 'addConstraint', constraint: { type: 'midpoint', point: center, line: diagonal } });
    return { state: { center: null }, effects: [send(batch)] };
  },
  preview(state, cursor) {
    if (!state.center || !cursor) {
      return NO_PREVIEW;
    }
    const [a, b, c, d] = corners(oppositeCorner(state.center.position, cursor.position), cursor.position);
    return { ...NO_PREVIEW, segments: [...rectangleSegments([a, b, c, d]), [a, c], [b, d]] };
  },
  anchor: () => null,
};

/** A straight slot as the slot tool lays it out around the axis from its first centre to its second. */
export interface SlotLayout {
  readonly radius: number;
  /**
   * The ends of the sides in order around the slot: the side left of the axis from the first centre to the second,
   * then the side right of it from the second centre back to the first.
   */
  readonly corners: Corners;
  /** The points in the middle of the arcs: around the second centre, then around the first. */
  readonly mids: readonly [SketchPosition, SketchPosition];
  /** The angle of the axis from the x axis, in radians. */
  readonly axis: number;
}

/**
 * The straight slot around the centres `first` and `second` whose radius is the distance of `width` from the axis
 * through them; none if the centres coincide or `width` lies on the axis.
 */
export function slotLayout(first: SketchPosition, second: SketchPosition, width: SketchPosition): SlotLayout | null {
  const length = distance(first, second);
  if (length === 0) {
    return null;
  }
  const [ux, uy] = [(second[0] - first[0]) / length, (second[1] - first[1]) / length];
  const radius = Math.abs((width[1] - first[1]) * ux - (width[0] - first[0]) * uy);
  if (radius === 0) {
    return null;
  }
  const at = (center: SketchPosition, along: number, across: number): SketchPosition => [
    center[0] + along * ux - across * uy,
    center[1] + along * uy + across * ux,
    0,
  ];
  return {
    radius,
    corners: [at(first, 0, radius), at(second, 0, radius), at(second, 0, -radius), at(first, 0, -radius)],
    mids: [at(second, radius, 0), at(first, -radius, 0)],
    axis: Math.atan2(uy, ux),
  };
}

/** The outline of a slot, for the preview: its two sides and its two half circles, each clockwise around the slot. */
function slotOutline(
  first: SketchPosition,
  second: SketchPosition,
  layout: SlotLayout,
): Pick<ToolPreview, 'segments' | 'arcs'> {
  const [a, b, c, d] = layout.corners;
  const { radius, axis } = layout;
  return {
    segments: [
      [a, b],
      [c, d],
    ],
    arcs: [
      { center: second, radius, from: axis + Math.PI / 2, sweep: -Math.PI },
      { center: first, radius, from: axis - Math.PI / 2, sweep: -Math.PI },
    ],
  };
}

/** The state of the slot tool: the two centres, once placed. */
export interface SlotState {
  readonly first: Snap | null;
  readonly second: Snap | null;
}

const NO_SLOT: SlotState = { first: null, second: null };

/**
 * A straight slot from the centres of its ends and a point that sets its width: two lines and two half circles on
 * four shared points, each line `Tangent` to both arcs, the arcs with `EqualRadius`. The lines are thereby parallel;
 * a `Parallel` would be redundant. A second centre placed on the horizontal or vertical of the first gets
 * `HorizontalPoints` or `VerticalPoints`.
 */
export const SLOT_TOOL: SketchTool<SlotState> = {
  id: 'slot',
  initial: () => NO_SLOT,
  handle(state, event, context) {
    if (event.type === 'escape') {
      return escape(state.first !== null, NO_SLOT);
    }
    const snapped = snapOf(event);
    if (event.type !== 'down' || !snapped) {
      return stay(state);
    }
    if (!state.first) {
      return stay({ first: snapped, second: null });
    }
    if (!state.second) {
      return samePosition(state.first.position, snapped.position) ? stay(state) : stay({ ...state, second: snapped });
    }
    const layout = slotLayout(state.first.position, state.second.position, snapped.position);
    if (!layout) {
      return stay(state);
    }
    const [a, b, c, d] = layout.corners;
    const batch = new SketchBatch();
    const first = pointRef(state.first, batch);
    const second = pointRef(state.second, batch);
    const inference = state.second.inference;
    if (inference) {
      const type = inference === 'horizontal' ? 'horizontalPoints' : 'verticalPoints';
      batch.add({ type: 'addConstraint', constraint: { type, a: first, b: second } });
    }
    const pa = freePoint(a, batch);
    const pb = freePoint(b, batch);
    const pc = freePoint(c, batch);
    const pd = freePoint(d, batch);
    const secondMid = freePoint(layout.mids[0], batch);
    const firstMid = freePoint(layout.mids[1], batch);
    const left = addEntity(batch, { type: 'line', start: pa, end: pb }, context);
    const secondArc = addEntity(batch, { type: 'arc', center: second, start: pb, mid: secondMid, end: pc }, context);
    const right = addEntity(batch, { type: 'line', start: pc, end: pd }, context);
    const firstArc = addEntity(batch, { type: 'arc', center: first, start: pd, mid: firstMid, end: pa }, context);
    const tangents = [
      [left, secondArc],
      [secondArc, right],
      [right, firstArc],
      [firstArc, left],
    ] as const;
    for (const [curveA, curveB] of tangents) {
      batch.add({ type: 'addConstraint', constraint: { type: 'tangent', curveA, curveB } });
    }
    batch.add({ type: 'addConstraint', constraint: { type: 'equalRadius', a: firstArc, b: secondArc } });
    return { state: NO_SLOT, effects: [send(batch)] };
  },
  preview(state, cursor) {
    if (!state.first || !cursor) {
      return NO_PREVIEW;
    }
    if (!state.second) {
      return {
        ...NO_PREVIEW,
        segments: [[state.first.position, cursor.position]],
        inference: cursor.inference && { kind: cursor.inference, at: cursor.position },
      };
    }
    const layout = slotLayout(state.first.position, state.second.position, cursor.position);
    return layout
      ? { ...NO_PREVIEW, ...slotOutline(state.first.position, state.second.position, layout) }
      : { ...NO_PREVIEW, segments: [[state.first.position, state.second.position]] };
  },
  anchor: (state) => (state.second ? null : (state.first?.position ?? null)),
};

/** A circle from its centre and a point on it; a point it was snapped to gets `PointOnCurve`. */
export const CIRCLE_TOOL: SketchTool<CenterState> = {
  id: 'circle',
  initial: () => ({ center: null }),
  handle(state, event, context) {
    if (event.type === 'escape') {
      return escape(state.center !== null, { center: null });
    }
    const snapped = snapOf(event);
    if (event.type !== 'down' || !snapped) {
      return stay(state);
    }
    if (!state.center) {
      return stay({ center: snapped });
    }
    const radius = distance(state.center.position, snapped.position);
    if (radius === 0) {
      return stay(state);
    }
    const batch = new SketchBatch();
    const center = pointRef(state.center, batch);
    const circle = addEntity(batch, { type: 'circle', center, radius }, context);
    if (snapped.target.kind === 'point') {
      batch.add({
        type: 'addConstraint',
        constraint: { type: 'pointOnCurve', point: named(snapped.target.point), curve: circle },
      });
    }
    return { state: { center: null }, effects: [send(batch)] };
  },
  preview(state, cursor) {
    if (!state.center || !cursor) {
      return NO_PREVIEW;
    }
    const radius = distance(state.center.position, cursor.position);
    return {
      ...NO_PREVIEW,
      arcs: [{ center: state.center.position, radius, from: 0, sweep: 2 * Math.PI }],
      segments: [[state.center.position, cursor.position]],
    };
  },
  anchor: () => null,
};

/** The state of the arc tool: centre, start, and the angle swept by the pointer since the start. */
export interface ArcState {
  readonly center: Snap | null;
  readonly start: Snap | null;
  /** The swept angle in radians, positive counterclockwise. */
  readonly sweep: number;
  /** The pointer's angle around the centre at the last event. */
  readonly last: number;
}

const NO_ARC: ArcState = { center: null, start: null, sweep: 0, last: 0 };

/** The angle of a position around a centre. */
function angleAround(center: SketchPosition, position: SketchPosition): number {
  return Math.atan2(position[1] - center[1], position[0] - center[0]);
}

/** The arc's state after the pointer moved to a position: the sweep follows the pointer the short way round. */
function swept(state: ArcState, position: SketchPosition): ArcState {
  if (!state.center || !state.start) {
    return state;
  }
  const angle = angleAround(state.center.position, position);
  let delta = angle - state.last;
  if (delta > Math.PI) {
    delta -= 2 * Math.PI;
  } else if (delta < -Math.PI) {
    delta += 2 * Math.PI;
  }
  return { ...state, sweep: state.sweep + delta, last: angle };
}

/** The position on a circle at an angle. */
function onCircle(center: SketchPosition, radius: number, angle: number): SketchPosition {
  return [center[0] + radius * Math.cos(angle), center[1] + radius * Math.sin(angle), 0];
}

/**
 * A circular arc from its centre, its start and its end. The pointer's motion around the centre decides the
 * direction; the end lies on the circle through the start (unless it snaps to a point), and a new point in the middle
 * of the arc tells the kernel which way it runs.
 */
export const ARC_TOOL: SketchTool<ArcState> = {
  id: 'arc',
  initial: () => NO_ARC,
  handle(state, event, context) {
    if (event.type === 'escape') {
      return escape(state.center !== null, NO_ARC);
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
      return stay({ ...state, start: snapped, sweep: 0, last: angleAround(state.center.position, snapped.position) });
    }
    if (moved.sweep === 0 || Math.abs(moved.sweep) >= 2 * Math.PI) {
      return stay(moved);
    }
    const centre = state.center.position;
    const radius = distance(centre, state.start.position);
    const from = angleAround(centre, state.start.position);
    const batch = new SketchBatch();
    const center = pointRef(state.center, batch);
    const start = pointRef(state.start, batch);
    const end =
      snapped.target.kind === 'point'
        ? pointRef(snapped, batch)
        : freePoint(onCircle(centre, radius, from + moved.sweep), batch);
    const mid = freePoint(onCircle(centre, radius, from + moved.sweep / 2), batch);
    addEntity(batch, { type: 'arc', center, start, mid, end }, context);
    return { state: NO_ARC, effects: [send(batch)] };
  },
  preview(state, cursor) {
    if (!state.center || !cursor) {
      return NO_PREVIEW;
    }
    const centre = state.center.position;
    if (!state.start) {
      return { ...NO_PREVIEW, segments: [[centre, cursor.position]] };
    }
    const radius = distance(centre, state.start.position);
    const from = angleAround(centre, state.start.position);
    return {
      ...NO_PREVIEW,
      arcs: [{ center: centre, radius, from, sweep: swept(state, cursor.position).sweep }],
      segments: [[centre, state.start.position]],
    };
  },
  anchor: () => null,
};

/** The circle through three positions of the sketch's plane, or none if they lie on a line. */
export function circleThrough(
  a: SketchPosition,
  b: SketchPosition,
  c: SketchPosition,
): { readonly center: SketchPosition; readonly radius: number } | null {
  const [bx, by] = [b[0] - a[0], b[1] - a[1]];
  const [cx, cy] = [c[0] - a[0], c[1] - a[1]];
  const d = 2 * (bx * cy - by * cx);
  if (d === 0) {
    return null;
  }
  const [bb, cc] = [bx * bx + by * by, cx * cx + cy * cy];
  const ux = (cy * bb - by * cc) / d;
  const uy = (bx * cc - cx * bb) / d;
  return { center: [a[0] + ux, a[1] + uy, 0], radius: Math.hypot(ux, uy) };
}

/** An angle in [0, 2π). */
function turn(angle: number): number {
  const t = angle % (2 * Math.PI);
  return t < 0 ? t + 2 * Math.PI : t;
}

/**
 * The arc from `start` to `end` that runs through `through`: its circle, the angle of its start and its signed sweep
 * (positive counterclockwise); none if the three lie on a line.
 */
export function arcThrough(start: SketchPosition, end: SketchPosition, through: SketchPosition): PreviewArc | null {
  const circle = circleThrough(start, end, through);
  if (!circle) {
    return null;
  }
  const from = angleAround(circle.center, start);
  const counterclockwise = turn(angleAround(circle.center, end) - from);
  const passes = turn(angleAround(circle.center, through) - from) < counterclockwise;
  return {
    center: circle.center,
    radius: circle.radius,
    from,
    sweep: passes ? counterclockwise : counterclockwise - 2 * Math.PI,
  };
}

/** The state of the 3-point arc tool: the start and the end, once placed. */
export interface ThreePointArcState {
  readonly start: Snap | null;
  readonly end: Snap | null;
}

const NO_THREE_POINT_ARC: ThreePointArcState = { start: null, end: null };

/**
 * A circular arc through three points: its start, its end, and a third point the arc runs through, which sets its
 * bulge. A new centre and a new point in the middle of the arc tell the kernel the circle and the way the arc runs;
 * a third point snapped to a point of the sketch gets `PointOnCurve`.
 */
export const THREE_POINT_ARC_TOOL: SketchTool<ThreePointArcState> = {
  id: 'threePointArc',
  initial: () => NO_THREE_POINT_ARC,
  handle(state, event, context) {
    if (event.type === 'escape') {
      return escape(state.start !== null, NO_THREE_POINT_ARC);
    }
    const snapped = snapOf(event);
    if (event.type !== 'down' || !snapped) {
      return stay(state);
    }
    if (!state.start) {
      return stay({ start: snapped, end: null });
    }
    if (!state.end) {
      return samePosition(state.start.position, snapped.position) ? stay(state) : stay({ ...state, end: snapped });
    }
    const arc = arcThrough(state.start.position, state.end.position, snapped.position);
    if (!arc) {
      return stay(state);
    }
    const batch = new SketchBatch();
    const center = freePoint(arc.center, batch);
    const start = pointRef(state.start, batch);
    const end = pointRef(state.end, batch);
    const mid = freePoint(onCircle(arc.center, arc.radius, arc.from + arc.sweep / 2), batch);
    const entity = addEntity(batch, { type: 'arc', center, start, mid, end }, context);
    if (snapped.target.kind === 'point') {
      batch.add({
        type: 'addConstraint',
        constraint: { type: 'pointOnCurve', point: named(snapped.target.point), curve: entity },
      });
    }
    return { state: NO_THREE_POINT_ARC, effects: [send(batch)] };
  },
  preview(state, cursor) {
    if (!state.start || !cursor) {
      return NO_PREVIEW;
    }
    if (!state.end) {
      return { ...NO_PREVIEW, segments: [[state.start.position, cursor.position]] };
    }
    const arc = arcThrough(state.start.position, state.end.position, cursor.position);
    return arc
      ? { ...NO_PREVIEW, arcs: [arc] }
      : { ...NO_PREVIEW, segments: [[state.start.position, state.end.position]] };
  },
  anchor: (state) => (state.end ? null : (state.start?.position ?? null)),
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
