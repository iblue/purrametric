// The sketcher's tools as small state machines: a tool turns pointer and key events into a new state and effects
// (drawing actions for the kernel, a drag step, a selection, a dimension to type). Tools are pure: they never call
// the store or the viewer, so that they are tested by feeding events.
import type { NameId } from '@purrametric/protocol';
import type { SketchAction, SketchPosition, SketchRef, Ticket } from '@purrametric/store';
import type { ScreenPoint } from '@purrametric/viewer/api';

import type { DimensionDraft } from './dimensions';
import type { SketchLookup } from './sketch-model';
import type { Inference, SketchHit, Snap } from './snap';

/** The tools of the sketcher. */
export type SketchToolId = 'select' | 'line' | 'rect' | 'circle' | 'arc' | 'point' | 'dimension' | 'trim';

/** The pointer as a tool sees it. */
export interface ToolInput {
  /** The snapped position, or none if the pointer has no point in the sketch's plane. */
  readonly snap: Snap | null;
  /** The unsnapped position in the sketch's coordinates, or none. */
  readonly position: SketchPosition | null;
  /** What lies under the pointer. */
  readonly hit: SketchHit | null;
  readonly screen: ScreenPoint;
  /** Whether the selection is extended (Ctrl, Shift or Cmd held). */
  readonly toggle: boolean;
}

/** An event for a tool. */
export type ToolEvent =
  | { readonly type: 'down'; readonly input: ToolInput }
  | { readonly type: 'move'; readonly input: ToolInput }
  | { readonly type: 'up'; readonly input: ToolInput }
  | { readonly type: 'doubleClick'; readonly input: ToolInput }
  | { readonly type: 'escape' }
  | { readonly type: 'enter' };

/** What a tool asks for. */
export type ToolEffect =
  /** Run drawing actions on the sketch. */
  | { readonly type: 'actions'; readonly actions: readonly SketchAction[] }
  /** Pull a point towards a position (while dragging). */
  | { readonly type: 'drag'; readonly point: NameId; readonly target: SketchPosition }
  /** Select objects, or toggle them in the selection. */
  | { readonly type: 'select'; readonly names: readonly NameId[]; readonly toggle: boolean }
  /** Let the user type the value of a dimension. */
  | {
      readonly type: 'dimension';
      readonly draft: DimensionDraft;
      readonly at: ScreenPoint;
      readonly replaces: NameId | null;
    }
  /** Leave the tool for the selection. */
  | { readonly type: 'exitTool' };

/** What a tool may read. */
export interface ToolContext {
  /** A new ticket for an object to create. */
  readonly ticket: () => Ticket;
  /** Whether new entities are construction geometry. */
  readonly construction: boolean;
  readonly lookup: SketchLookup;
}

/** A tool's new state and its effects. */
export interface ToolStep<S> {
  readonly state: S;
  readonly effects: readonly ToolEffect[];
}

/** A circular arc to preview, in the sketch's coordinates; angles in radians from the x axis, counterclockwise. */
export interface PreviewArc {
  readonly center: SketchPosition;
  readonly radius: number;
  readonly from: number;
  /** Signed: positive counterclockwise. */
  readonly sweep: number;
}

/** What a tool shows while it works, in the sketch's coordinates. */
export interface ToolPreview {
  readonly segments: readonly (readonly [SketchPosition, SketchPosition])[];
  readonly arcs: readonly PreviewArc[];
  readonly points: readonly SketchPosition[];
  /** An alignment with the anchor, drawn as a marker at the pointer. */
  readonly inference: { readonly kind: Inference; readonly at: SketchPosition } | null;
  /** Objects the tool has picked so far, emphasized like the selection. */
  readonly picked: readonly NameId[];
}

/** A preview showing nothing. */
export const NO_PREVIEW: ToolPreview = { segments: [], arcs: [], points: [], inference: null, picked: [] };

/** A tool of the sketcher with its state type. */
export interface SketchTool<S> {
  readonly id: SketchToolId;
  /** The state when the tool is chosen. */
  initial(): S;
  /** The next state after an event. */
  handle(state: S, event: ToolEvent, context: ToolContext): ToolStep<S>;
  /** What to draw for a state, with the pointer at `cursor`. */
  preview(state: S, cursor: Snap | null): ToolPreview;
  /** The position the tool draws from, for aligning the pointer with it, or none. */
  anchor(state: S): SketchPosition | null;
}

/** A tool together with its current state, so that tools of different state types can be held alike. */
export interface ToolInstance {
  readonly id: SketchToolId;
  handle(event: ToolEvent, context: ToolContext): readonly ToolEffect[];
  preview(cursor: Snap | null): ToolPreview;
  anchor(): SketchPosition | null;
}

/**
 * Starts a tool in its initial state.
 *
 * # Preconditions
 * None.
 */
export function instantiate<S>(tool: SketchTool<S>): ToolInstance {
  let state = tool.initial();
  return {
    id: tool.id,
    handle(event, context) {
      const step = tool.handle(state, event, context);
      state = step.state;
      return step.effects;
    },
    preview: (cursor) => tool.preview(state, cursor),
    anchor: () => tool.anchor(state),
  };
}

/** A snapped position with the actions that create its point, deferred until the tool commits. */
export interface PlannedPoint {
  readonly ref: SketchRef;
  readonly position: SketchPosition;
  /** The actions that create the point; empty if it exists (or an earlier commit creates it). */
  readonly create: readonly SketchAction[];
}

/**
 * The point a snap stands for: the existing point it snapped to, or a new point with the relation to what it
 * snapped to (`Midpoint` on a line's middle, `PointOnCurve` on a curve).
 *
 * # Preconditions
 * None.
 */
export function planPoint(snapped: Snap, context: ToolContext): PlannedPoint {
  const { target, position } = snapped;
  if (target.kind === 'point') {
    return { ref: { name: target.point }, position, create: [] };
  }
  const ticket = context.ticket();
  const add: SketchAction = { type: 'addPoint', ticket, position };
  switch (target.kind) {
    case 'midpoint':
      return {
        ref: ticket,
        position,
        create: [
          add,
          { type: 'addConstraint', constraint: { type: 'midpoint', point: ticket, line: { name: target.line } } },
        ],
      };
    case 'curve':
      return {
        ref: ticket,
        position,
        create: [
          add,
          { type: 'addConstraint', constraint: { type: 'pointOnCurve', point: ticket, curve: { name: target.curve } } },
        ],
      };
    case 'free':
      return { ref: ticket, position, create: [add] };
  }
}

/** A new free point at a position. */
export function freePoint(position: SketchPosition, context: ToolContext): PlannedPoint {
  return planPoint({ position, target: { kind: 'free' }, inference: null }, context);
}

/** The same point after its creation was committed: later actions refer to it without creating it again. */
export function committed(point: PlannedPoint): PlannedPoint {
  return { ...point, create: [] };
}

/** Whether two positions coincide in the sketch: the same point, so nothing could be drawn between them. */
export function samePosition(a: SketchPosition, b: SketchPosition): boolean {
  return a[0] === b[0] && a[1] === b[1];
}
