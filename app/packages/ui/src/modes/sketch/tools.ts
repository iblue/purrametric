// The sketcher's tools as small state machines: a tool turns pointer and key events into a new state and effects
// (a batch of operations for the kernel, a drag step, a selection, a dimension to type). Tools are pure: they never
// call the store or the viewer, so that they are tested by feeding events. Everything one gesture creates (a
// rectangle with its constraints, a line with the relations its snaps implied) is one batch, one step of the
// sketch's history.
import type { NameId, Revived, SketchView } from '@purrametric/protocol';
import { named, type Op, type Ref, type SketchBatch, type SketchPosition } from '@purrametric/store';
import type { ScreenPoint } from '@purrametric/viewer/api';

import type { Candidate, DimensionDraft, ValuePlace } from './dimensions';
import type { SketchLookup } from './sketch-model';
import type { Inference, SketchHit, Snap } from './snap';

/** The tools of the sketcher. */
export type SketchToolId =
  | 'select'
  | 'line'
  | 'rect'
  | 'centerRect'
  | 'slot'
  | 'circle'
  | 'arc'
  | 'threePointArc'
  | 'point'
  | 'dimension'
  | 'trim';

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
  | { readonly type: 'enter' }
  /** The tool's last batch was applied; `created` lists what each of its operations created. */
  | { readonly type: 'applied'; readonly created: Revived<SketchView>['created'] }
  /** The tool's last batch was refused, or no kernel answered. */
  | { readonly type: 'refused' }
  /** The kernel measured the dimensions a pick allows (none if it did not answer), after a `measure` effect. */
  | { readonly type: 'candidates'; readonly picks: readonly NameId[]; readonly candidates: readonly Candidate[] };

/** What a tool asks for. */
export type ToolEffect =
  /**
   * Apply a batch of operations to the sketch. The tool then gets `applied` or `refused` before any other event but
   * pointer moves, so that it can refer to what the batch created.
   */
  | { readonly type: 'batch'; readonly ops: readonly Op[] }
  /** Pull a point towards a position (while dragging). */
  | { readonly type: 'drag'; readonly point: NameId; readonly target: SketchPosition }
  /** Drag an entity from where it was grabbed towards a position. */
  | {
      readonly type: 'dragEntity';
      readonly entity: NameId;
      readonly grab: SketchPosition;
      readonly target: SketchPosition;
    }
  /** End the drag: the sketch as dragged becomes a step of the history. */
  | { readonly type: 'endDrag' }
  /** Select objects, or toggle them in the selection. */
  | { readonly type: 'select'; readonly names: readonly NameId[]; readonly toggle: boolean }
  /** Let the user type a value: of a dimension, or the distance of an offset. */
  | { readonly type: 'dimension'; readonly draft: DimensionDraft; readonly place: ValuePlace }
  /** Ask the kernel for the dimensions a pick allows; the tool gets them as `candidates`. */
  | { readonly type: 'measure'; readonly picks: readonly NameId[] }
  /** Leave the tool for the selection. */
  | { readonly type: 'exitTool' };

/** What a tool may read. */
export interface ToolContext {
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
  /** A dimension about to be placed, with its label at a position of the sketch, drawn in the preview's colour. */
  readonly dimension: { readonly candidate: Candidate; readonly label: SketchPosition } | null;
  /** The label of a dimension being moved, at a position of the sketch. */
  readonly movedLabel: { readonly constraint: NameId; readonly label: SketchPosition } | null;
}

/** A preview showing nothing. */
export const NO_PREVIEW: ToolPreview = {
  segments: [],
  arcs: [],
  points: [],
  inference: null,
  picked: [],
  dimension: null,
  movedLabel: null,
};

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

/**
 * Adds the point a snap stands for to a batch and returns the reference to it: the existing point it snapped to, or
 * a new point with the relation to what it snapped to (`Midpoint` on a line's middle, `PointOnCurve` on a curve).
 *
 * # Preconditions
 * None.
 */
export function pointRef(snapped: Snap, batch: SketchBatch): Ref {
  const { target, position } = snapped;
  if (target.kind === 'point') {
    return named(target.point);
  }
  const point = batch.add({ type: 'addPoint', position });
  if (target.kind === 'midpoint') {
    batch.add({ type: 'addConstraint', constraint: { type: 'midpoint', point, line: named(target.line) } });
  } else if (target.kind === 'curve') {
    batch.add({ type: 'addConstraint', constraint: { type: 'pointOnCurve', point, curve: named(target.curve) } });
  }
  return point;
}

/** Adds a new free point at a position to a batch. */
export function freePoint(position: SketchPosition, batch: SketchBatch): Ref {
  return batch.add({ type: 'addPoint', position });
}

/** The effect that sends a batch. */
export function send(batch: SketchBatch): ToolEffect {
  return { type: 'batch', ops: batch.ops };
}

/** Whether two positions coincide in the sketch: the same point, so nothing could be drawn between them. */
export function samePosition(a: SketchPosition, b: SketchPosition): boolean {
  return a[0] === b[0] && a[1] === b[1];
}
