// The sketcher's tools as small state machines: a tool turns pointer and key events into a new state and effects
// (a batch of operations for the kernel, a drag step, a selection, a dimension to type). Tools are pure: they never
// call the store or the viewer, so that they are tested by feeding events. Everything one gesture creates (a
// rectangle with its constraints, a line with the relations its snaps implied) is one batch, one step of the
// sketch's history.
import type { ContinuityLevel, InstanceIndex, NameId, Revived, SketchView } from '@purrametric/protocol';
import { named, type Op, type Ref, type SketchBatch, type SketchPosition, turned } from '@purrametric/store';
import type { ScreenPoint } from '@purrametric/viewer/api';

import type { ChamferOptions } from './chamfer-tool';
import type { DimensionGeometry } from './dimension-geometry';
import type { Candidate, DimensionDraft, ValuePlace } from './dimensions';
import type { DragWay } from './drag-way';
import type { MirrorPicks } from './mirror-tool';
import type { PatternDraft } from './pattern-draft';
import { type OpConstraint, type Seen, type SketchLookup, SPANNING_DEGREE } from './sketch-model';
import {
  type Excluded,
  type KeepsLevel,
  NOTHING_EXCLUDED,
  NOTHING_LEVEL,
  offeredCurves,
  type SketchHit,
  type Snap,
  type SnapScope,
  WHOLE_SCOPE,
} from './snap';
import type { PlaneAxes } from './space';

/** The tools of the sketcher. */
export type SketchToolId =
  | 'select'
  | 'line'
  | 'rect'
  | 'centerRect'
  | 'slot'
  | 'polygon'
  | 'circle'
  | 'ellipse'
  | 'arc'
  | 'threePointArc'
  | 'tangentArc'
  | 'conic'
  | 'spline'
  | 'controlPointSpline'
  | 'text'
  | 'point'
  | 'dimension'
  | 'trim'
  | 'split'
  | 'insertSplinePoint'
  | 'extend'
  | 'fillet'
  | 'chamfer'
  | 'bridge'
  | 'mirror'
  | 'linearPattern'
  | 'circularPattern'
  | 'curvePattern';

/**
 * What a line being drawn starts on: an existing point, if it starts at one, and the curves its start lies on, each as
 * found on its turn (see `Seen`).
 */
export interface LineOrigin {
  readonly point: Seen | null;
  readonly curves: readonly Seen[];
}

/** The pointer as a tool sees it. */
export interface ToolInput {
  /** The snapped position, or none if the pointer has no point in the sketch's plane. */
  readonly snap: Snap | null;
  /** The unsnapped position in the sketch's coordinates, or none. */
  readonly position: SketchPosition | null;
  /** What lies under the pointer. */
  readonly hit: SketchHit | null;
  /**
   * The instance of the pattern whose page is open whose marker is under the pointer, in front of `hit`; none if not
   * given.
   */
  readonly instance?: Revived<InstanceIndex> | null;
  readonly screen: ScreenPoint;
  /**
   * The way the drag of what the tool holds in a 3D sketch goes (see `DragWay`), with the place of the pointer on it,
   * whatever object it snaps to; none if not given.
   */
  readonly drag?: { readonly way: DragWay; readonly place: SketchPosition | null } | null;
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
  | { readonly type: 'candidates'; readonly picks: readonly Seen[]; readonly candidates: readonly Candidate[] };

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
  /**
   * End the drag: the sketch as dragged becomes a step of the history, with the operations that letting go means, e.g. the
   * relation with what the point was dropped on.
   */
  | { readonly type: 'endDrag'; readonly ops: readonly Op[] }
  /** Select objects, or toggle them in the selection. */
  | { readonly type: 'select'; readonly names: readonly NameId[]; readonly toggle: boolean }
  /** Let the user type a value: of a dimension, or the distance of an offset. */
  | { readonly type: 'dimension'; readonly draft: DimensionDraft; readonly place: ValuePlace }
  /** Ask the kernel for the dimensions a pick allows; the tool gets them as `candidates`. */
  | { readonly type: 'measure'; readonly picks: readonly Seen[] }
  /** Let the user type the string of a text, which becomes the selection. */
  | { readonly type: 'editText'; readonly text: NameId }
  /** Let the clicks of the mirror tool pick the entities to mirror, or the line. */
  | { readonly type: 'mirrorPicks'; readonly picks: MirrorPicks }
  /** The pattern the tool holds from now on, and the field of its page that takes the clicks, or none. */
  | { readonly type: 'pattern'; readonly draft: PatternDraft; readonly field: string | null }
  /** Open the page of a pattern of the sketch. */
  | { readonly type: 'editPattern'; readonly pattern: NameId }
  /** Leave the tool for the selection. */
  | { readonly type: 'exitTool' };

/** The text the text tool places: its string, the name of its font, and its height in mm. */
export interface TextDraft {
  readonly text: string;
  readonly font: string;
  readonly height: number;
}

/**
 * The font a new text is set in until the user chooses another: Open Sans, an open font of the Latin, Greek and Cyrillic
 * scripts, which comes with the application.
 */
export const DEFAULT_TEXT_FONT = 'OpenSans-Regular.ttf';

/** The radius the fillet tool rounds with until the user chooses another, in mm. */
export const DEFAULT_FILLET_RADIUS = 2;

/** The fewest sides of a polygon, as the kernel takes them. */
export const MIN_POLYGON_SIDES = 3;

/** The most sides of a polygon, as the kernel takes them. */
export const MAX_POLYGON_SIDES = 100;

/** The sides a polygon has until the user chooses another number: a hexagon, as bolt heads and nuts have. */
export const DEFAULT_POLYGON_SIDES = 6;

/** The lowest degree of a spline by control points: a line, its control polygon itself. */
export const MIN_SPLINE_DEGREE = 1;

/** The highest degree of a spline by control points: that of every curve of the kernel. */
export const MAX_SPLINE_DEGREE = 11;

/**
 * The degree a spline by control points is drawn with until the user chooses another: cubic, the lowest degree of a
 * spline of more than one span, and the one a spline through points has.
 */
export const DEFAULT_SPLINE_DEGREE = SPANNING_DEGREE;

/** What the page of the bridge sets for one of its ends: the continuity with the curve there, and the tension. */
export interface BridgeEndOptions {
  readonly continuity: ContinuityLevel;
  /** The tension as the kernel takes it for an end of G1 or more: above 0, 1 its natural value. */
  readonly tension: number;
  /** Whether the bridge leaves a curve it touches inside against the other end instead of towards it. */
  readonly flip: boolean;
}

/**
 * The options of an end of a bridge until the user chooses others: tangent, the lowest continuity that makes the bridge
 * continue the curve, with the natural tension, which spreads the control points of a straight bridge evenly.
 */
export const DEFAULT_BRIDGE_END: BridgeEndOptions = { continuity: 'G1', tension: 1, flip: false };

/** The height a new text has until the user chooses another, in mm. */
export const DEFAULT_TEXT_HEIGHT = 10;

/** What a tool may read. */
export interface ToolContext {
  /** Whether new entities are construction geometry. */
  readonly construction: boolean;
  /** The text the text tool places. */
  readonly text: TextDraft;
  /** The number of sides of the polygon the polygon tool draws. */
  readonly polygonSides: number;
  /** The degree of the spline the tool of the spline by control points draws, at most as its points allow. */
  readonly splineDegree: number;
  /** The radius of the arc the fillet tool rounds a corner with, in mm. */
  readonly filletRadius: number;
  /** How the chamfer tool measures the chamfer it cuts a corner by. */
  readonly chamfer: ChamferOptions;
  /** The options of the first and the second end of the bridge the bridge tool makes. */
  readonly bridgeEnds: readonly [BridgeEndOptions, BridgeEndOptions];
  /**
   * What a click of the mirror tool was chosen to pick (see `mirrorPicks`), by the tool, its keys and its page before
   * the event: no setting that a click carries from when it was made.
   */
  readonly mirrorPicks: MirrorPicks;
  /** The pattern the tool of the patterns was chosen for, to change it; none for a new one. */
  readonly editedPattern: NameId | null;
  /**
   * The pattern the tool of the patterns holds, as its events and its page left it before the event (as `mirrorPicks`);
   * none without one.
   */
  readonly pattern: PatternDraft | null;
  /** The field of the page of that pattern that takes the clicks, chosen before the event as well, or none. */
  readonly activeField: string | null;
  /** The selected objects. */
  readonly selection: readonly NameId[];
  /**
   * The directions x and y of the plane free positions go on now, in the sketch's coordinates: those of a planar
   * sketch, in a 3D sketch those of the work plane.
   */
  readonly plane: PlaneAxes;
  readonly lookup: SketchLookup;
  /**
   * Whether two positions lie so close on the screen that the second click repeats the first, as the two of a double
   * click by a hand that shakes do (see `staysClick`): nothing is drawn between them.
   */
  readonly sameClick: (a: SketchPosition, b: SketchPosition) => boolean;
}

/** A tool's new state and its effects. */
export interface ToolStep<S> {
  readonly state: S;
  readonly effects: readonly ToolEffect[];
}

/** What a tool shows itself while it works, in the sketch's coordinates; what it will create the kernel previews. */
export interface ToolPreview {
  readonly segments: readonly (readonly [SketchPosition, SketchPosition])[];
  readonly points: readonly SketchPosition[];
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
  points: [],
  picked: [],
  dimension: null,
  movedLabel: null,
};

/** A tool of the sketcher with its state type. */
export interface SketchTool<S> {
  readonly id: SketchToolId;
  /** The state when the tool is chosen. */
  initial(): S;
  /** The step the tool begins with: what it takes over from what was selected when it was chosen; none if not given. */
  begin?(context: ToolContext): ToolStep<S>;
  /** The next state after an event. */
  handle(state: S, event: ToolEvent, context: ToolContext): ToolStep<S>;
  /** The batch a click at `cursor` would send, for the kernel to preview; none if the click would send none. */
  draft?(state: S, cursor: Snap, context: ToolContext): SketchBatch | null;
  /**
   * The batch that would end what the tool has drawn so far, as Enter does, for the kernel to preview where a click at
   * the pointer would send none: on the click placed last, and with the pointer outside the view. None if there is
   * nothing to end yet, or if not given.
   */
  ended?(state: S, context: ToolContext): SketchBatch | null;
  /**
   * The operations the tool holds ready wherever the pointer is, for the kernel to preview: what its page describes and
   * Enter makes; none if there are none, or if not given.
   */
  pending?(context: ToolContext): readonly Op[] | null;
  /** What to draw for a state, with the pointer at `cursor`. */
  preview(state: S, cursor: Snap | null): ToolPreview;
  /** The position the tool draws from, for aligning the pointer with it, or none. */
  anchor(state: S): SketchPosition | null;
  /**
   * Where the tool took hold of what it moves (a pressed point, the place a pressed curve was grabbed), or the last
   * place it was given for what it draws: the work plane of a 3D sketch and the axes the pointer follows there pass
   * through it while there is no anchor; none if not given.
   */
  held?(state: S): SketchPosition | null;
  /** The way the drag of what the tool holds goes from there (see `DragWay`); none if it drags nothing or not given. */
  way?(state: S): DragWay | null;
  /**
   * The state after the user took another work plane: what the tool moves goes on from where it is now; unchanged if
   * not given.
   */
  onNewPlane?(state: S, lookup: SketchLookup): S;
  /**
   * The dimension whose label the tool places now: a free position of a 3D sketch goes on its plane (see
   * `dimensionPlane`) instead of the work plane; none if it places none.
   */
  labelOf?(state: S, lookup: SketchLookup): DimensionGeometry | null;
  /**
   * Whether the tool draws a line from its anchor now, so that the directions and the tangent points and feet from the
   * anchor mean something, and what the line starts on. None if it draws none.
   */
  lineFrom?(state: S): LineOrigin | null;
  /** The objects that are no targets for the pointer, e.g. what is being dragged; none if not given. */
  excluded?(state: S, lookup: SketchLookup): Excluded;
  /** The alignments that what the tool moves keeps anyway (see `KeepsLevel`); none if not given. */
  keepsLevel?(state: S, lookup: SketchLookup): KeepsLevel;
  /** Whether the tool uses what the pointer snaps to now, so that it is marked; yes if not given. */
  marksSnap?(state: S): boolean;
  /** What the pointer can snap to now; everything if not given. */
  snapScope?(state: S): SnapScope;
  /**
   * Which objects of the sketch and of the model before it a click means now, those the tool can work on: they go
   * before others in its reach, a curve also before a point and an axis of the origin (see `hitTest`). A tool that
   * takes points as well names them too. The nearest, whatever it is, if not given or none is in reach, so that a click
   * on another one says why it is refused.
   */
  prefers?(state: S, context: ToolContext): ((object: NameId) => boolean) | null;
  /** The positions placed already that a click on them means again (see `SnapOptions.placed`); none if not given. */
  placed?(state: S): readonly SketchPosition[];
  /**
   * The state after the history of the sketch changed otherwise than by a batch of the tool, by an undo, a redo or a
   * command: without what the sketch no longer holds, so that no later batch names it. The state itself if not given.
   */
  revised?(state: S, lookup: SketchLookup): S;
  /**
   * The state before the last click the tool holds and has sent nothing for, which an undo takes back before anything
   * of the sketch; null if it holds none. Never one if not given: a tool that sends every click at once.
   */
  back?(state: S): S | null;
  /**
   * What the click that `back` takes from `state` changes beyond the state of the tool, once it is taken back; nothing
   * if not given. For a tool whose page holds what is clicked.
   */
  undone?(state: S, context: ToolContext): readonly ToolEffect[];
}

/** A tool together with its current state, so that tools of different state types can be held alike. */
export interface ToolInstance {
  readonly id: SketchToolId;
  /** See `SketchTool.begin`; to be called once, before the first event. */
  begin(context: ToolContext): readonly ToolEffect[];
  handle(event: ToolEvent, context: ToolContext): readonly ToolEffect[];
  /**
   * The operations to preview: those the tool holds ready (see `SketchTool.pending`), else those a click at `cursor`
   * would send, else those that would end what is drawn so far (see `SketchTool.ended`); none without any of them.
   */
  draft(cursor: Snap | null, context: ToolContext): readonly Op[] | null;
  preview(cursor: Snap | null): ToolPreview;
  anchor(): SketchPosition | null;
  held(): SketchPosition | null;
  way(): DragWay | null;
  /** Takes over another work plane (see `SketchTool.onNewPlane`). */
  takePlane(lookup: SketchLookup): void;
  labelOf(lookup: SketchLookup): DimensionGeometry | null;
  /** See `SketchTool.lineFrom`. */
  lineFrom(): LineOrigin | null;
  /** See `SketchTool.excluded`. */
  excluded(lookup: SketchLookup): Excluded;
  /** See `SketchTool.keepsLevel`. */
  keepsLevel(lookup: SketchLookup): KeepsLevel;
  /** See `SketchTool.marksSnap`. */
  marksSnap(): boolean;
  /** See `SketchTool.snapScope`. */
  snapScope(): SnapScope;
  /** See `SketchTool.prefers`. */
  prefers(context: ToolContext): ((object: NameId) => boolean) | null;
  /** See `SketchTool.placed`. */
  placed(): readonly SketchPosition[];
  /** Takes over a change of the history of the sketch that no batch of the tool made (see `SketchTool.revised`). */
  revise(lookup: SketchLookup): void;
  /** Whether the tool holds a click it can take back (see `SketchTool.back`). */
  canGoBack(): boolean;
  /** Takes back the last click the tool holds; nothing without one. Returns what follows (see `SketchTool.undone`). */
  goBack(context: ToolContext): readonly ToolEffect[];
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
    begin(context) {
      const step = tool.begin?.(context);
      state = step?.state ?? state;
      return step?.effects ?? [];
    },
    handle(event, context) {
      const step = tool.handle(state, event, context);
      state = step.state;
      return step.effects;
    },
    draft: (cursor, context) =>
      tool.pending?.(context) ??
      (cursor && tool.draft?.(state, cursor, context)?.ops) ??
      tool.ended?.(state, context)?.ops ??
      null,
    preview: (cursor) => tool.preview(state, cursor),
    anchor: () => tool.anchor(state),
    held: () => tool.held?.(state) ?? null,
    way: () => tool.way?.(state) ?? null,
    takePlane(lookup) {
      state = tool.onNewPlane?.(state, lookup) ?? state;
    },
    labelOf: (lookup) => tool.labelOf?.(state, lookup) ?? null,
    lineFrom: () => tool.lineFrom?.(state) ?? null,
    excluded: (lookup) => tool.excluded?.(state, lookup) ?? NOTHING_EXCLUDED,
    keepsLevel: (lookup) => tool.keepsLevel?.(state, lookup) ?? NOTHING_LEVEL,
    marksSnap: () => tool.marksSnap?.(state) ?? true,
    snapScope: () => tool.snapScope?.(state) ?? WHOLE_SCOPE,
    prefers: (context) => tool.prefers?.(state, context) ?? null,
    placed: () => tool.placed?.(state) ?? [],
    revise(lookup) {
      state = tool.revised?.(state, lookup) ?? state;
    },
    canGoBack: () => (tool.back?.(state) ?? null) !== null,
    goBack(context) {
      const before = tool.back?.(state) ?? null;
      if (before === null) {
        return [];
      }
      const effects = tool.undone?.(state, context) ?? [];
      state = before;
      return effects;
    },
  };
}

/**
 * The existing point a snap stands for, if it stands for one, as found on its turn: a point it snapped to, or the
 * centre, the middle or an outermost point of an edge outside the sketch or the place where one pierces its plane, which
 * is a point of its reference geometry.
 */
function existingPoint({ target, position }: Snap): Ref | null {
  if (target.kind === 'point') {
    return turned(named(target.point), target.turn);
  }
  if (target.kind !== 'offered') {
    return null;
  }
  switch (target.offered.type) {
    case 'center':
      return turned({ type: 'pointOf', curve: target.offered.curve, role: 'center' }, target.turn);
    case 'arcMiddle':
      return turned({ type: 'pointOf', curve: target.offered.curve, role: 'mid' }, target.turn);
    case 'outermost':
      return turned({ type: 'pointOf', curve: target.offered.curve, role: target.offered.end }, target.turn);
    case 'pierce':
      // Only a planar sketch is offered one, which has no other turns.
      return { type: 'pierce', curve: target.offered.curve, near: { type: 'place', at: position } };
    case 'intersection':
    case 'quadrant':
    case 'tangent':
    case 'foot':
    case 'midpoint':
      return null;
  }
}

/**
 * Adds to a batch the relations a snap implies for a point of the sketch that lies where it is not yet related:
 * `Midpoint` on a line's middle, `PointOnCurve` on a curve, on what the kernel's points lie on and on the extension of a
 * line, horizontal or vertical with the centre of a quadrant and with every point it is aligned with; each with the
 * object as found on its turn. No relation is made with the curve `without`, on any turn, if one is given.
 *
 * `point` lies where the snap is: a new point at its position, or an existing point found on another turn of a Surface
 * Sketch, which sees the snap from there (see `relativeTo`).
 *
 * # Preconditions
 * `snapped` stands for no existing point.
 */
export function relate(point: Ref, snapped: Snap, batch: SketchBatch, without: NameId | null = null): void {
  const constrain = (constraint: OpConstraint) => batch.add({ type: 'addConstraint', constraint });
  const onCurve = (curve: NameId, turn: number) => {
    if (curve !== without) {
      constrain({ type: 'pointOnCurve', point, curve: turned(named(curve), turn) });
    }
  };
  const middleOf = (line: NameId, turn: number) => {
    if (line !== without) {
      constrain({ type: 'midpoint', point, curve: turned(named(line), turn) });
    }
  };
  const { target, alignments, paths } = snapped;
  if (target.kind === 'midpoint') {
    middleOf(target.line, target.turn);
  } else if (target.kind === 'curve') {
    onCurve(target.curve, target.turn);
  } else if (target.kind === 'offered') {
    const { offered, turn } = target;
    switch (offered.type) {
      case 'intersection':
        for (const on of offeredCurves(offered, turn)) {
          onCurve(on.name, on.turn);
        }
        break;
      case 'quadrant': {
        onCurve(offered.curve, turn);
        const type = offered.axis === 'horizontal' ? 'horizontalPoints' : 'verticalPoints';
        constrain({ type, a: point, b: turned({ type: 'pointOf', curve: offered.curve, role: 'center' }, turn) });
        break;
      }
      case 'tangent':
      case 'foot':
        onCurve(offered.curve, turn);
        break;
      case 'midpoint':
        middleOf(offered.curve, turn);
        break;
      case 'center':
      case 'arcMiddle':
      case 'outermost':
      case 'pierce':
        break;
    }
  }
  for (const { axis, point: other, turn } of alignments) {
    const type = axis === 'horizontal' ? 'horizontalPoints' : 'verticalPoints';
    constrain({ type, a: point, b: turned(named(other), turn) });
  }
  // The straight line through a line holds a point; the tangent at the end of an arc is no object a relation could name.
  for (const { curve, turn, straight } of paths) {
    if (straight) {
      onCurve(curve, turn);
    }
  }
}

/**
 * Adds the point a snap stands for to a batch and returns the reference to it: the existing point it stands for, or a
 * new point with the relations of the snap.
 *
 * # Preconditions
 * None.
 */
export function pointRef(snapped: Snap, batch: SketchBatch): Ref {
  const existing = existingPoint(snapped);
  if (existing) {
    return existing;
  }
  const point = batch.add({ type: 'addPoint', position: snapped.position });
  relate(point, snapped, batch);
  return point;
}

/**
 * Adds to a batch what a snap means for an existing point of the sketch let go there: it becomes the existing point the
 * snap stands for, or gets the relations of the snap.
 *
 * # Preconditions
 * `point` is a point of the sketch and no target of the snap; a point found on another turn sees the snap from there
 * (see `relativeTo`).
 */
export function snapPoint(point: NameId, snapped: Snap, batch: SketchBatch): void {
  const existing = existingPoint(snapped);
  if (existing) {
    batch.add({ type: 'mergePoints', keep: existing, remove: named(point) });
  } else {
    relate(named(point), snapped, batch);
  }
}

/** The point of the sketch under the pointer, as found on its turn: the one it hits, else the one it snapped to. */
export function pointUnder({ hit, snap }: ToolInput): Seen | null {
  if (hit?.kind === 'point') {
    return { name: hit.name, turn: hit.turn };
  }
  return snap?.target.kind === 'point' ? { name: snap.target.point, turn: snap.target.turn } : null;
}

/** The effect that sends a batch. */
export function send(batch: SketchBatch): ToolEffect {
  return { type: 'batch', ops: batch.ops };
}

/** Whether two positions coincide in the sketch: the same point, so nothing could be drawn between them. */
export function samePosition(a: SketchPosition, b: SketchPosition): boolean {
  return a.every((coordinate, axis) => coordinate === b[axis]);
}
