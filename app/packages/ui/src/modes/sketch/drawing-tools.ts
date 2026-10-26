// The tools that draw: line (as a chain), rectangle, circle, arc and point. Each collects clicks, shows what it will
// create, and on the last click emits the actions that create the points, the entity and the relations the snaps
// implied, in one run.
import type { SketchAction, SketchPosition } from '@purrametric/store';

import {
  committed,
  freePoint,
  NO_PREVIEW,
  planPoint,
  type PlannedPoint,
  samePosition,
  type SketchTool,
  type ToolContext,
  type ToolEvent,
  type ToolStep,
} from './tools';
import type { Snap } from './snap';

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

/** The constraint for an alignment of a line's end with its start. */
function alignment(snapped: Snap, line: SketchAction & { type: 'addEntity' }): SketchAction[] {
  if (!snapped.inference || !line.ticket) {
    return [];
  }
  const type = snapped.inference === 'horizontal' ? 'horizontalLine' : 'verticalLine';
  return [{ type: 'addConstraint', constraint: { type, line: line.ticket } }];
}

/** The state of the line tool: the start of the next segment, if one is placed. */
export interface LineState {
  readonly start: PlannedPoint | null;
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
    if (event.type === 'escape') {
      return escape(state.start !== null, { start: null });
    }
    if (event.type === 'enter' || event.type === 'doubleClick') {
      return stay({ start: null });
    }
    const snapped = snapOf(event);
    if (event.type !== 'down' || !snapped) {
      return stay(state);
    }
    if (!state.start) {
      return stay({ start: planPoint(snapped, context) });
    }
    if (samePosition(state.start.position, snapped.position)) {
      return stay(state);
    }
    const end = planPoint(snapped, context);
    const line = {
      type: 'addEntity',
      ticket: context.ticket(),
      geometry: { type: 'line', start: state.start.ref, end: end.ref },
      construction: context.construction,
    } as const;
    const actions = [...state.start.create, ...end.create, line, ...alignment(snapped, line)];
    const closes = snapped.target.kind === 'point';
    return { state: { start: closes ? null : committed(end) }, effects: [{ type: 'actions', actions }] };
  },
  preview(state, cursor) {
    if (!state.start || !cursor) {
      return NO_PREVIEW;
    }
    return {
      ...NO_PREVIEW,
      segments: [[state.start.position, cursor.position]],
      inference: cursor.inference && { kind: cursor.inference, at: cursor.position },
    };
  },
  anchor: (state) => state.start?.position ?? null,
};

/** The state of the rectangle tool: the first corner, if placed. */
export interface CornerState {
  readonly corner: Snap | null;
}

/** The four corners of a rectangle from two opposite ones, in order around it. */
type Corners = readonly [SketchPosition, SketchPosition, SketchPosition, SketchPosition];

function corners(a: SketchPosition, c: SketchPosition): Corners {
  return [a, [c[0], a[1], 0], c, [a[0], c[1], 0]];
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
    const [a, b, c, d] = corners(state.corner.position, snapped.position);
    if (a[0] === c[0] || a[1] === c[1]) {
      return stay(state);
    }
    const pa = planPoint(state.corner, context);
    const pb = freePoint(b, context);
    const pc = planPoint(snapped, context);
    const pd = freePoint(d, context);
    const sides = [
      [pa, pb, 'horizontalLine'],
      [pb, pc, 'verticalLine'],
      [pc, pd, 'horizontalLine'],
      [pd, pa, 'verticalLine'],
    ] as const;
    const actions: SketchAction[] = [...pa.create, ...pb.create, ...pc.create, ...pd.create];
    for (const [from, to, type] of sides) {
      const ticket = context.ticket();
      actions.push(
        {
          type: 'addEntity',
          ticket,
          geometry: { type: 'line', start: from.ref, end: to.ref },
          construction: context.construction,
        },
        { type: 'addConstraint', constraint: { type, line: ticket } },
      );
    }
    return { state: { corner: null }, effects: [{ type: 'actions', actions }] };
  },
  preview(state, cursor) {
    if (!state.corner || !cursor) {
      return NO_PREVIEW;
    }
    const [a, b, c, d] = corners(state.corner.position, cursor.position);
    return {
      ...NO_PREVIEW,
      segments: [
        [a, b],
        [b, c],
        [c, d],
        [d, a],
      ],
    };
  },
  anchor: () => null,
};

/** The state of the circle tool: the centre, if placed. */
export interface CenterState {
  readonly center: Snap | null;
}

/** The distance of two positions in the sketch's plane. */
function distance(a: SketchPosition, b: SketchPosition): number {
  return Math.hypot(b[0] - a[0], b[1] - a[1]);
}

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
    const center = planPoint(state.center, context);
    const ticket = context.ticket();
    const actions: SketchAction[] = [
      ...center.create,
      {
        type: 'addEntity',
        ticket,
        geometry: { type: 'circle', center: center.ref, radius },
        construction: context.construction,
      },
    ];
    if (snapped.target.kind === 'point') {
      actions.push({
        type: 'addConstraint',
        constraint: { type: 'pointOnCurve', point: { name: snapped.target.point }, curve: ticket },
      });
    }
    return { state: { center: null }, effects: [{ type: 'actions', actions }] };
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
    const center = planPoint(state.center, context);
    const start = planPoint(state.start, context);
    const end =
      snapped.target.kind === 'point'
        ? planPoint(snapped, context)
        : freePoint(onCircle(centre, radius, from + moved.sweep), context);
    const mid = freePoint(onCircle(centre, radius, from + moved.sweep / 2), context);
    const actions: SketchAction[] = [
      ...center.create,
      ...start.create,
      ...end.create,
      ...mid.create,
      {
        type: 'addEntity',
        ticket: context.ticket(),
        geometry: { type: 'arc', center: center.ref, start: start.ref, mid: mid.ref, end: end.ref },
        construction: context.construction,
      },
    ];
    return { state: NO_ARC, effects: [{ type: 'actions', actions }] };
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

/** A point entity: a point that means something on its own, e.g. the centre of a hole. */
export const POINT_TOOL: SketchTool<null> = {
  id: 'point',
  initial: () => null,
  handle(state, event, context: ToolContext) {
    if (event.type === 'escape') {
      return { state, effects: [{ type: 'exitTool' }] };
    }
    const snapped = snapOf(event);
    if (event.type !== 'down' || !snapped) {
      return stay(state);
    }
    const point = planPoint(snapped, context);
    const actions: SketchAction[] = [
      ...point.create,
      {
        type: 'addEntity',
        ticket: null,
        geometry: { type: 'point', point: point.ref },
        construction: context.construction,
      },
    ];
    return { state, effects: [{ type: 'actions', actions }] };
  },
  preview: (_state, cursor) => (cursor ? { ...NO_PREVIEW, points: [cursor.position] } : NO_PREVIEW),
  anchor: () => null,
};
