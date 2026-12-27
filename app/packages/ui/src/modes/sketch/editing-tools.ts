// The tools that work on what exists: selecting and dragging, trimming, splitting, extending, bridging the ends of two
// curves, inserting a point into a spline, and dimensioning.
import type { NameId } from '@purrametric/protocol';
import { named, type Op, type Ref, SketchBatch, type SketchPosition, turned } from '@purrametric/store';
import { type ScreenPoint, staysClick, vec3 } from '@purrametric/viewer/api';

import { cornersToCut, cornerUnder, type PointedCorner } from './corner';
import {
  type Candidate,
  chooseCandidate,
  existingDimension,
  existingOffsetDraft,
  isDimension,
  OFFSET_PAGE,
  placementOps,
} from './dimensions';
import type { DragWay } from './drag-way';
import { offTurn } from './flat';
import { patternMadeOf } from './pattern-draft';
import { isSource } from './picks';
import {
  canBeCutBack,
  curveEnds,
  entityPoints,
  hasRelation,
  hasTwoEnds,
  isCurveEntity,
  isEditable,
  isExtendable,
  isFixed,
  isFreeform,
  isOfOwnEntities,
  isLeg,
  legsOf,
  linesOnLegs,
  outsideKind,
  piecesThrough,
  type Seen,
  type SketchLookup,
  type ViewGeometry,
} from './sketch-model';
import {
  type Excluded,
  hitName,
  type KeepsLevel,
  NOTHING_EXCLUDED,
  NOTHING_LEVEL,
  relativeTo,
  type SketchHit,
  type Snap,
  type SnapScope,
  WHOLE_SCOPE,
} from './snap';
import {
  type BridgeEndOptions,
  NO_PREVIEW,
  relate,
  send,
  type SketchTool,
  type SketchToolId,
  snapPoint,
  type ToolContext,
  type ToolEffect,
  type ToolInput,
  type ToolStep,
} from './tools';

/**
 * What the selection tool pressed: a point or an entity as found on its turn, which a drag moves (from the position it
 * was grabbed at, where it is seen), or a dimension's label, which a drag places. The work plane of a 3D sketch and the
 * axes the pointer follows pass through `through`: where the point was or the entity was grabbed, and once the user
 * took another plane, where it had come to by then. From there the drag goes its `way`.
 */
type Pressed =
  | {
      readonly kind: 'point';
      readonly point: Seen;
      readonly through: SketchPosition;
      readonly way: DragWay;
      readonly at: ScreenPoint;
    }
  | {
      readonly kind: 'curve';
      readonly entity: Seen;
      readonly grab: SketchPosition;
      readonly through: SketchPosition;
      readonly way: DragWay;
      readonly at: ScreenPoint;
    }
  | { readonly kind: 'label'; readonly constraint: NameId; readonly at: ScreenPoint };

/** The state of the selection tool: what is pressed, whether it is being dragged, and where a dragged label is. */
export interface SelectState {
  readonly pressed: Pressed | null;
  readonly dragging: boolean;
  /** Where the dragged label is, in the sketch's coordinates. */
  readonly label: SketchPosition | null;
  /** Where the pointer last took the dragged point or entity, on its turn; none before it moved. */
  readonly target: SketchPosition | null;
}

const RELEASED: SelectState = { pressed: null, dragging: false, label: null, target: null };

/** A dragged curve goes with the pointer wherever it is: it takes no object, only an axis in space. */
const TAKES_NOTHING: SnapScope = { kind: 'nothing' };

/**
 * What pressing a hit lets the selection tool drag, or none for what can only be selected: an object of the model before
 * the sketch, what the sketch took from the model, which follows it, and the origin.
 */
function pressedOf(hit: SketchHit, lookup: SketchLookup, at: ScreenPoint): Pressed | null {
  switch (hit.kind) {
    case 'label':
      return { kind: 'label', constraint: hit.constraint, at };
    case 'face':
    case 'plane':
      return null;
    case 'point': {
      const point = { name: hit.name, turn: hit.turn };
      const through = lookup.point(hit.name) && !isFixed(hit.name, lookup) ? lookup.seenPosition(point) : null;
      return through && { kind: 'point', point, through, way: 'open', at };
    }
    case 'curve':
      return lookup.entity(hit.name) && !isFixed(hit.name, lookup)
        ? {
            kind: 'curve',
            entity: { name: hit.name, turn: hit.turn },
            grab: hit.position,
            through: hit.position,
            way: 'open',
            at,
          }
        : null;
  }
}

/** What is pressed with its drag on the way `way`; as it is without one, and a label, which goes to the pointer. */
function onWay(pressed: Pressed, way: DragWay | null): Pressed {
  return way === null || pressed.kind === 'label' ? pressed : { ...pressed, way };
}

/**
 * Where a drag takes a point with the pointer at `input`: to what it snaps to. In a 3D sketch an object under the
 * pointer lies in front of the way of the drag or behind it, so there the point stays on its way, below the mark of the
 * object, until it is let go (see `droppedOn`): what the pointer only passes over moves nothing in depth.
 */
function takenTo({ snap, position, drag }: ToolInput): SketchPosition | null {
  return drag && snap?.target.kind !== 'free' ? drag.place : (snap?.position ?? position);
}

/** Whether the sketch still holds what is pressed. */
function isHeld(pressed: Pressed, lookup: SketchLookup): boolean {
  switch (pressed.kind) {
    case 'point':
      return lookup.point(pressed.point.name) !== null;
    case 'curve':
      return lookup.entity(pressed.entity.name) !== null;
    case 'label':
      return lookup.constraint(pressed.constraint) !== null;
  }
}

/**
 * The operations a point, as found on its turn, let go at a snap means, seen from that turn, but for the relations it has
 * already, e.g. with the curve it slides along; none if it means nothing new or the turn is no longer shown.
 */
function letGo(point: Seen, snapped: Snap | null, lookup: SketchLookup): readonly Op[] {
  const turn = lookup.turn(point.turn);
  if (!snapped || !turn) {
    return [];
  }
  const batch = new SketchBatch();
  snapPoint(point.name, relativeTo(snapped, turn), batch);
  return batch.ops.filter((op) => op.type !== 'addConstraint' || !hasRelation(op.constraint, lookup));
}

/**
 * Adds to `moving`, what moves with the dragged point `point`, what offsets of curves of the sketch move with it: where it
 * is a point of such an offset the curves this is taken from, with their points, and those they are taken from in turn;
 * then every offset taken from a curve that moves. No point comes to lie on the parallel of its own curve.
 *
 * # Cost
 * O(offsets · (entities + points)).
 */
function addOffsetsAlong(point: NameId, moving: Set<NameId>, lookup: SketchLookup): void {
  const { derivations, entities, points } = lookup.sketch;
  // In the order they were made: each is taken from curves drawn before it.
  const offsets = derivations.filter(isOfOwnEntities);
  const above = new Set<NameId>();
  const of = lookup.point(point)?.derivation ?? null;
  if (of !== null) {
    above.add(of);
  }
  for (const { name, ownSources = [] } of offsets.toReversed()) {
    if (above.has(name)) {
      for (const source of ownSources.flatMap((taken) => lookup.entity(taken) ?? [])) {
        for (const moved of [source.name, ...entityPoints(source.geometry)]) {
          moving.add(moved);
        }
        if (source.derivation !== null) {
          above.add(source.derivation);
        }
      }
    }
  }
  for (const { name, ownSources = [] } of offsets) {
    if (ownSources.some((source) => moving.has(source))) {
      for (const made of [...entities, ...points].filter(({ derivation }) => derivation === name)) {
        moving.add(made.name);
      }
    }
  }
}

/**
 * What a dragged point, as found on its turn, must not snap to: itself, the entities on it and the curves the sketch
 * holds it on, which move with it on every turn (a line that turns with the handle of a spline lies under the pointer
 * wherever it goes, and the handle would stick to it), and on its own turn the other points of the entities on it,
 * which it would collapse them onto, and the lines on the legs of a conic or a spline among them: with its shoulder on
 * one, or an end on the leg of the other, a conic is none, and the polygon of a spline folds onto itself. Their copies on
 * other turns lie elsewhere and stay targets: a point let go on the copy of the other end of its line closes a ring.
 * Nor to the offsets that go along with these curves, and a point of an offset not to what this is taken from
 * (see `addOffsetsAlong`).
 */
function hangingOn({ name: point, turn: on }: Seen, lookup: SketchLookup): Excluded {
  const moving = new Set<NameId>([point, ...(lookup.point(point)?.heldOn ?? [])]);
  const collapsing = new Set<NameId>();
  for (const { name, geometry } of lookup.sketch.entities) {
    const points = entityPoints(geometry);
    if (points.includes(point)) {
      moving.add(name);
      for (const other of points) {
        collapsing.add(other);
      }
      for (const leg of linesOnLegs(geometry, lookup.sketch)) {
        collapsing.add(leg);
      }
    }
  }
  addOffsetsAlong(point, moving, lookup);
  return (name, turn) => moving.has(name) || (turn === on && collapsing.has(name));
}

/**
 * The alignments a dragged point keeps wherever it goes: those with the points the sketch holds level with it. They go
 * with it, so the line through one of them lies under the pointer all along the drag, and the point would stick to it as
 * to a curve that holds it (see `hangingOn`). This counts for their copies on other turns as well.
 */
function levelWith(point: NameId, lookup: SketchLookup): KeepsLevel {
  const { sameX, sameY } = lookup.point(point) ?? {};
  return (axis, other) => {
    const there = lookup.point(other);
    return axis === 'vertical'
      ? sameX !== undefined && there?.sameX === sameX
      : sameY !== undefined && there?.sameY === sameY;
  };
}

/**
 * The last step of the drag of a point, as found on its turn, in a 3D sketch: to the object it is let go on, which the
 * drag left aside until then (see `takenTo`). None where it was taken along already.
 */
function droppedOn(point: Seen, { snap, drag }: ToolInput, lookup: SketchLookup): readonly ToolEffect[] {
  const target = drag && snap && snap.target.kind !== 'free' ? lookup.fromTurn(point.turn, snap.position) : null;
  return target ? [{ type: 'drag', point: point.name, target }] : [];
}

/** The effect that lets the user change the value of an existing dimension. */
function editDimension(constraint: NameId, lookup: SketchLookup, at: ScreenPoint): ToolEffect | null {
  const view = lookup.constraint(constraint);
  const spec = view?.constraint;
  if (!spec || !isDimension(spec)) {
    return null;
  }
  const draft = existingDimension(constraint, spec, view.dimension?.expression ?? null);
  return { type: 'dimension', draft, place: { kind: 'view', at } };
}

/** The effect that lets the user type the string of the text `name`, or none if it is no text. */
function editText(name: NameId, lookup: SketchLookup): ToolEffect | null {
  return lookup.entity(name)?.geometry.type === 'text' ? { type: 'editText', text: name } : null;
}

/**
 * The editor of the distance of the offset an entity belongs to, on the page of Offset Entities; none for an entity of
 * no offset.
 */
function editOffset(entity: NameId, lookup: SketchLookup): ToolEffect | null {
  const derivation = lookup.entity(entity)?.derivation;
  const view = derivation === undefined || derivation === null ? null : lookup.derivation(derivation);
  const draft = view && existingOffsetDraft(view);
  return draft ? { type: 'dimension', draft, place: OFFSET_PAGE } : null;
}

/** The effect that opens the page of the pattern an entity is an instance or a step of, or none for any other. */
function editPattern(entity: NameId, lookup: SketchLookup): ToolEffect | null {
  const pattern = patternMadeOf(entity, lookup);
  return pattern === null ? null : { type: 'editPattern', pattern };
}

/** The batch that places a dimension's label at a position of the sketch, or none for a constraint of no dimension. */
function moveLabel(constraint: NameId, label: SketchPosition, lookup: SketchLookup): ToolEffect | null {
  const anchor = lookup.constraint(constraint)?.dimension?.anchor;
  if (anchor === undefined) {
    return null;
  }
  const batch = new SketchBatch();
  batch.add({ type: 'setLabel', constraint: named(constraint), label: vec3.sub(label, anchor) });
  return send(batch);
}

/**
 * Selects points, entities and constraints (their labels) and objects of the model before the sketch, extends the
 * selection with a modifier, and drags: a point (the kernel solves the sketch with the point pulled towards the
 * pointer), an entity (a line moves with the pointer, a circle or arc takes the radius out to it), or a dimension's
 * label (placed where it is let go). A double click on a dimension's label edits its value, one on an entity what it
 * belongs to: the pattern of an instance or of a step, the string of a text, the distance of an offset.
 */
export const SELECT_TOOL: SketchTool<SelectState> = {
  id: 'select',
  initial: () => RELEASED,
  handle(state, event, context): ToolStep<SelectState> {
    switch (event.type) {
      case 'escape':
        return { state: RELEASED, effects: [{ type: 'select', names: [], toggle: false }] };
      case 'enter':
      case 'applied':
      case 'refused':
      case 'candidates':
        return { state, effects: [] };
      case 'down': {
        const { hit, toggle, screen } = event.input;
        if (!hit) {
          return { state: RELEASED, effects: toggle ? [] : [{ type: 'select', names: [], toggle: false }] };
        }
        return {
          state: { ...RELEASED, pressed: pressedOf(hit, context.lookup, screen) },
          effects: [{ type: 'select', names: [hitName(hit)], toggle }],
        };
      }
      case 'move': {
        const { position, screen, drag } = event.input;
        const pressed = state.pressed && onWay(state.pressed, drag?.way ?? null);
        const moved = takenTo(event.input);
        if (!pressed || !position || !moved) {
          return { state: { ...state, pressed }, effects: [] };
        }
        // A slightly shaky click on a point still selects it instead of moving it.
        const dragging = state.dragging || !staysClick(pressed.at, screen);
        const next = { pressed, dragging, label: null, target: dragging ? moved : null };
        switch (pressed.kind) {
          case 'label':
            return { state: { ...next, label: dragging ? position : null }, effects: [] };
          // A point or an entity found on another turn is moved there: the kernel moves the object itself by as
          // much, on the main turn.
          case 'point': {
            const target = context.lookup.fromTurn(pressed.point.turn, moved);
            return {
              state: next,
              effects: dragging && target ? [{ type: 'drag', point: pressed.point.name, target }] : [],
            };
          }
          case 'curve': {
            const grab = context.lookup.fromTurn(pressed.entity.turn, pressed.grab);
            const target = context.lookup.fromTurn(pressed.entity.turn, moved);
            return {
              state: next,
              effects:
                dragging && grab && target ? [{ type: 'dragEntity', entity: pressed.entity.name, grab, target }] : [],
            };
          }
        }
      }
      case 'up': {
        const { pressed, label } = state;
        if (!state.dragging || !pressed) {
          return { state: RELEASED, effects: [] };
        }
        if (pressed.kind === 'curve') {
          return { state: RELEASED, effects: [{ type: 'endDrag', ops: [] }] };
        }
        if (pressed.kind === 'point') {
          const ops = letGo(pressed.point, event.input.snap, context.lookup);
          return {
            state: RELEASED,
            effects: [...droppedOn(pressed.point, event.input, context.lookup), { type: 'endDrag', ops }],
          };
        }
        const effect = label && moveLabel(pressed.constraint, label, context.lookup);
        return { state: RELEASED, effects: effect ? [effect] : [] };
      }
      case 'doubleClick': {
        const { hit, screen } = event.input;
        const effect =
          hit?.kind === 'label'
            ? editDimension(hit.constraint, context.lookup, screen)
            : hit?.kind === 'curve'
              ? (editPattern(hit.name, context.lookup) ??
                editText(hit.name, context.lookup) ??
                editOffset(hit.name, context.lookup))
              : null;
        return { state: RELEASED, effects: effect ? [effect] : [] };
      }
    }
  },
  preview: (state) =>
    state.pressed?.kind === 'label' && state.label
      ? { ...NO_PREVIEW, movedLabel: { constraint: state.pressed.constraint, label: state.label } }
      : NO_PREVIEW,
  anchor: () => null,
  held: ({ pressed }) => (pressed?.kind === 'point' || pressed?.kind === 'curve' ? pressed.through : null),
  way: ({ pressed }) => (pressed?.kind === 'point' || pressed?.kind === 'curve' ? pressed.way : null),
  onNewPlane(state, lookup) {
    const { pressed, target } = state;
    switch (pressed?.kind) {
      case 'point':
        // The constraints may have kept it off the pointer.
        return {
          ...state,
          pressed: { ...pressed, through: lookup.seenPosition(pressed.point) ?? pressed.through, way: 'open' },
        };
      case 'curve':
        return { ...state, pressed: { ...pressed, through: target ?? pressed.through, way: 'open' } };
      case 'label':
      case undefined:
        return state;
    }
  },
  labelOf: ({ pressed }, lookup) =>
    pressed?.kind === 'label' ? (lookup.constraint(pressed.constraint)?.dimension?.geometry ?? null) : null,
  excluded: ({ pressed }, lookup) => (pressed?.kind === 'point' ? hangingOn(pressed.point, lookup) : NOTHING_EXCLUDED),
  keepsLevel: ({ pressed }, lookup) =>
    pressed?.kind === 'point' ? levelWith(pressed.point.name, lookup) : NOTHING_LEVEL,
  snapScope: ({ pressed }) => (pressed?.kind === 'curve' ? TAKES_NOTHING : WHOLE_SCOPE),
  // What is dragged is placed by what the pointer snaps to or follows; a label is not.
  marksSnap: ({ pressed, dragging }) => dragging && (pressed?.kind === 'point' || pressed?.kind === 'curve'),
  revised: (state, lookup) => (state.pressed === null || isHeld(state.pressed, lookup) ? state : RELEASED),
};

/**
 * A tool that does an operation on the entity of the sketch under the pointer that it takes, at the place of the entity
 * that is clicked (in the sketch's coordinates; found on another turn, moved back to where it lies on the entity
 * itself). An edge of the model is no entity of the sketch.
 */
function pickTool(
  id: SketchToolId,
  takes: (geometry: ViewGeometry) => boolean,
  op: (entity: Ref, position: SketchPosition) => Op,
): SketchTool<null> {
  return {
    id,
    initial: () => null,
    handle(state, event, context) {
      if (event.type === 'escape') {
        return { state, effects: [{ type: 'exitTool' }] };
      }
      const hit = event.type === 'down' ? event.input.hit : null;
      const entity = hit?.kind === 'curve' ? context.lookup.entity(hit.name) : null;
      const position = hit?.kind === 'curve' ? context.lookup.fromTurn(hit.turn, hit.position) : null;
      if (hit?.kind !== 'curve' || !entity || !takes(entity.geometry) || !position) {
        return { state, effects: [] };
      }
      const batch = new SketchBatch();
      batch.add(op(named(hit.name), position));
      return { state, effects: [send(batch)] };
    },
    preview: () => NO_PREVIEW,
    anchor: () => null,
    marksSnap: () => false,
    prefers: (_, { lookup }) => changeable(takes, lookup),
  };
}

/** Which curves a tool can change (see `isEditable`), of the kinds it `takes`. */
function changeable(takes: (geometry: ViewGeometry) => boolean, lookup: SketchLookup): (curve: NameId) => boolean {
  return (curve) => {
    const geometry = lookup.entity(curve)?.geometry;
    return geometry !== undefined && takes(geometry) && isEditable(curve, lookup);
  };
}

/** The curves of `takes` and every point of the sketch, for a tool to which a click on a point says something else. */
function pointsAnd(takes: (curve: NameId) => boolean, lookup: SketchLookup): (object: NameId) => boolean {
  return (object) => lookup.point(object) !== null || takes(object);
}

/** Trims the entity under the pointer: the kernel removes the piece between its intersections nearest the click. */
export const TRIM_TOOL = pickTool(
  'trim',
  () => true,
  (entity, pick) => ({ type: 'trim', entity, pick }),
);

/**
 * Inserts a point into the spline under the pointer (through points or by control points), at the point of its curve
 * nearest the click: the kernel gives a spline through points a fit point there and one by control points a control
 * point more, and the curve stays. A click on a point of the sketch inserts none beside it, and one on another curve
 * lets the kernel say that it takes none.
 */
export const INSERT_SPLINE_POINT_TOOL: SketchTool<null> = {
  ...pickTool(
    'insertSplinePoint',
    () => true,
    (entity, position) => ({ type: 'insertSplinePoint', entity, position }),
  ),
  prefers: (_, { lookup }) => pointsAnd(changeable(isFreeform, lookup), lookup),
};

/** How many pieces a split creates; the new point between them is the next object it creates. */
const SPLIT_PIECES = 2;

/** The state of the split tool: whether a click would split something, so that what it snaps to is marked. */
export interface SplitState {
  readonly splits: boolean;
}

/**
 * The batch that splits what is under the pointer, or none if there is nothing to split: a curve with two ends at its point
 * nearest to the snapped position, with the relations of the snap but for those with the curve itself, which the split
 * replaces by its pieces; or, at a point of the sketch, every such curve the point lies on. A curve found on another
 * turn is split where the curve itself lies, with the snap seen from that turn (see `relativeTo`).
 */
function splitBatch(hit: SketchHit | null, snapped: Snap | null, lookup: SketchLookup): SketchBatch | null {
  const batch = new SketchBatch();
  if (hit?.kind === 'point') {
    for (const entity of piecesThrough(hit.name, lookup)) {
      batch.add({ type: 'split', entity: named(entity), at: { type: 'at', point: named(hit.name) } });
    }
  } else if (hit?.kind === 'curve') {
    const entity = lookup.entity(hit.name);
    const turn = lookup.turn(hit.turn);
    if (entity && hasTwoEnds(entity.geometry) && turn) {
      const seen = snapped && relativeTo(snapped, turn);
      const position = seen?.position ?? offTurn(turn, hit.position);
      const between = batch.add(
        { type: 'split', entity: named(hit.name), at: { type: 'nearest', position } },
        SPLIT_PIECES,
      );
      if (seen) {
        relate(between, seen, batch, hit.name);
      }
    }
  }
  return batch.ops.length > 0 ? batch : null;
}

/** Splits the curve with two ends of the sketch under the pointer there, or every one a point under the pointer lies on. */
export const SPLIT_TOOL: SketchTool<SplitState> = {
  id: 'split',
  initial: () => ({ splits: false }),
  handle(state, event, { lookup }): ToolStep<SplitState> {
    if (event.type === 'escape') {
      return { state, effects: [{ type: 'exitTool' }] };
    }
    if (event.type !== 'down' && event.type !== 'move') {
      return { state, effects: [] };
    }
    const batch = splitBatch(event.input.hit, event.input.snap, lookup);
    return { state: { splits: batch !== null }, effects: batch && event.type === 'down' ? [send(batch)] : [] };
  },
  preview: () => NO_PREVIEW,
  anchor: () => null,
  marksSnap: ({ splits }) => splits,
  // At a point it splits what the point lies on, and at an end nothing.
  prefers: (_, { lookup }) => pointsAnd(changeable(hasTwoEnds, lookup), lookup),
};

/** The batch that rounds the corner `point` with the radius of the context. */
function filletBatch(point: NameId, context: ToolContext): SketchBatch {
  const batch = new SketchBatch();
  batch.add({ type: 'fillet', corner: named(point), radius: context.filletRadius });
  return batch;
}

/** The state of the fillet tool: the corner under the pointer, or none. */
export interface FilletState {
  readonly pointed: PointedCorner | null;
}

/**
 * Rounds the clicked corner of two curves that can be cut back (see `canBeCutBack`) using the radius on the page. The
 * kernel previews the arc at the corner under the pointer, as it defines it, and refuses a corner that takes no arc of
 * that radius. A corner with another curve, e.g. a spline, or with one taken from the model is not marked; a click on
 * it lets the kernel say why it stays.
 */
export const FILLET_TOOL: SketchTool<FilletState> = {
  id: 'fillet',
  initial: () => ({ pointed: null }),
  handle(state, event, context): ToolStep<FilletState> {
    if (event.type === 'escape') {
      return { state, effects: [{ type: 'exitTool' }] };
    }
    if (event.type === 'applied') {
      return { state: { pointed: null }, effects: [] };
    }
    if (event.type !== 'down' && event.type !== 'move') {
      return { state, effects: [] };
    }
    const pointed = cornerUnder(event.input, context.lookup, state.pointed);
    const effects = pointed !== null && event.type === 'down' ? [send(filletBatch(pointed.corner, context))] : [];
    // A corner it cannot round is neither marked nor previewed.
    return { state: { pointed: pointed && canBeCutBack(pointed.curves, context.lookup) ? pointed : null }, effects };
  },
  draft: ({ pointed }, _cursor, context) => (pointed ? filletBatch(pointed.corner, context) : null),
  preview: () => NO_PREVIEW,
  anchor: () => null,
  marksSnap: ({ pointed }) => pointed !== null,
  prefers: ({ pointed }, { lookup }) => cornersToCut(pointed, lookup, canBeCutBack),
  revised: () => ({ pointed: null }),
};

/** An end of a curve of the sketch, as found on a turn (see `Seen`). */
interface PickedEnd {
  readonly entity: NameId;
  /** The point at that end. */
  readonly end: NameId;
  /** The turn the curve is found on. */
  readonly turn: number;
}

/** The state of the extend tool: the end to extend, and what the pointer says to extend it to, as found on its turn. */
export interface ExtendState {
  readonly picked: PickedEnd | null;
  readonly target: Seen | null;
}

const NO_END: ExtendState = { picked: null, target: null };

/**
 * The end of a curve of the sketch that `takes` says that is meant under the pointer (see `curveEnds`), on the turn it
 * is found on: of a curve hit its end nearer to where it is hit; at a point of the sketch that of the only such curve
 * that ends there, where a leg stands for no curve of its own (see `isLeg`) and what a preview adds is none, as the
 * tool finds the same end while it shows what a click there makes. None if no end is meant.
 *
 * # Cost
 * O(entities) for a point, and for every line that ends there that of `isLeg`; O(1) for a curve.
 */
function pickedEnd(hit: SketchHit | null, lookup: SketchLookup, takes: (curve: NameId) => boolean): PickedEnd | null {
  const endsOf = (curve: NameId, geometry: ViewGeometry) => (takes(curve) ? curveEnds(geometry) : null);
  if (hit?.kind === 'point') {
    const { entities, previewed } = lookup.sketch;
    const ending = entities.filter(
      (entity) =>
        endsOf(entity.name, entity.geometry)?.includes(hit.name) === true &&
        !isLeg(entity, lookup.sketch) &&
        !previewed.includes(entity.name),
    );
    const [entity] = ending;
    return entity && ending.length === 1 ? { entity: entity.name, end: hit.name, turn: hit.turn } : null;
  }
  if (hit?.kind !== 'curve') {
    return null;
  }
  const geometry = lookup.entity(hit.name)?.geometry;
  const ends = geometry && endsOf(hit.name, geometry);
  if (!ends) {
    return null;
  }
  const distance = (point: NameId) => {
    const at = lookup.seenPosition({ name: point, turn: hit.turn });
    return at ? vec3.length(vec3.sub(at, hit.position)) : Infinity;
  };
  const [start, end] = ends;
  return { entity: hit.name, end: distance(start) < distance(end) ? start : end, turn: hit.turn };
}

/**
 * The end a click picks to extend: of a line, an arc or a spline that can be changed, else of another curve with two
 * ends, e.g. a conic, of which the kernel says at the click on the curve to extend to that it stays as it is. None
 * where `pickedEnd` finds neither.
 *
 * # Cost
 * That of `pickedEnd`.
 */
function endToExtend(hit: SketchHit | null, lookup: SketchLookup): PickedEnd | null {
  return pickedEnd(hit, lookup, changeable(isExtendable, lookup)) ?? pickedEnd(hit, lookup, () => true);
}

/**
 * What the pointer says to extend to, as found on its turn: another curve, of the sketch or of the model before it; the
 * picked curve on another turn is another curve, its copy there. The end itself, which the preview puts on the target
 * under the pointer, leaves what it was extended to.
 */
function extendTarget({ picked, target }: ExtendState, hit: SketchHit | null): Seen | null {
  if (picked === null || hit === null) {
    return null;
  }
  if (hit.kind === 'curve') {
    return hit.name === picked.entity && hit.turn === picked.turn ? null : { name: hit.name, turn: hit.turn };
  }
  return hit.kind === 'point' && hit.name === picked.end && hit.turn === picked.turn ? target : null;
}

/**
 * The batch that extends the picked end to the target, or none before both are known. The curve itself is extended,
 * to the copy of the target that lies to it as the target lies to the picked curve where both are seen.
 */
function extendBatch({ picked, target }: ExtendState): SketchBatch | null {
  if (picked === null || target === null) {
    return null;
  }
  const batch = new SketchBatch();
  batch.add({
    type: 'extend',
    entity: named(picked.entity),
    end: named(picked.end),
    target: turned(named(target.name), target.turn - picked.turn),
  });
  return batch;
}

/**
 * Extends a line, an arc or a spline of the sketch: the first click picks the end (see `endToExtend`), the second the
 * curve to extend it to, with a preview of the kernel over every curve. A click on the picked curve picks its end there
 * instead. Escape drops the end, then the tool.
 */
export const EXTEND_TOOL: SketchTool<ExtendState> = {
  id: 'extend',
  initial: () => NO_END,
  handle(state, event, { lookup }): ToolStep<ExtendState> {
    switch (event.type) {
      case 'escape':
        return { state: NO_END, effects: state.picked ? [] : [{ type: 'exitTool' }] };
      case 'applied':
        return { state: NO_END, effects: [] };
      case 'move':
        return { state: { ...state, target: extendTarget(state, event.input.hit) }, effects: [] };
      case 'down': {
        const { hit } = event.input;
        const next = { ...state, target: extendTarget(state, hit) };
        const batch = extendBatch(next);
        return batch
          ? { state: next, effects: [send(batch)] }
          : { state: { picked: endToExtend(hit, lookup) ?? state.picked, target: null }, effects: [] };
      }
      case 'up':
      case 'doubleClick':
      case 'enter':
      case 'refused':
      case 'candidates':
        return { state, effects: [] };
    }
  },
  draft: (state) => extendBatch(state),
  preview: ({ picked }) => (picked ? { ...NO_PREVIEW, picked: [picked.entity, picked.end] } : NO_PREVIEW),
  anchor: () => null,
  marksSnap: () => false,
  prefers: ({ picked }, { lookup }) => {
    if (picked !== null) {
      // The curve to extend to may be any. In the preview the picked one ends on it: the end point of a line or an arc
      // lies there and is found first, and of a spline, which gets a new one, the curve that is not the picked one.
      return (name) => name === picked.end || (name !== picked.entity && isSource(name, lookup));
    }
    const extendable = changeable(isExtendable, lookup);
    const legs = legsOf(lookup.sketch);
    // A leg is extended where it alone is meant, not in the place of its curve, which it runs along at its end.
    // A point several curves end at names none of them: there the curve under the pointer does.
    return (name) =>
      (extendable(name) && !legs.has(name)) || pickedEnd({ kind: 'point', name, turn: 0 }, lookup, extendable) !== null;
  },
  revised: (state, lookup) =>
    state.picked && lookup.entity(state.picked.entity) && lookup.point(state.picked.end) ? state : NO_END,
};

/**
 * Where a bridge touches a curve with two ends, of the sketch or of the model before it, as found on its turn (see
 * `Seen`): at an end point, or inside it at a place the kernel holds at its fraction of the curve, where it is seen.
 */
export interface BridgeTouch {
  readonly entity: NameId;
  readonly turn: number;
  readonly contact:
    { readonly type: 'end'; readonly point: NameId } | { readonly type: 'near'; readonly at: SketchPosition };
}

/**
 * The state of the bridge tool: the contact picked first, and the contact under the pointer that a click would pick
 * second.
 */
export interface BridgeState {
  readonly first: BridgeTouch | null;
  readonly second: BridgeTouch | null;
}

const NO_BRIDGE: BridgeState = { first: null, second: null };

/** The curves of a sketch that take a bridge at a place inside them, as they hold a point at a fraction of them. */
const TOUCHED_INSIDE: ReadonlySet<ViewGeometry['type']> = new Set(['line', 'arc', 'controlPointSpline', 'fixedCurve']);

/**
 * The contact the pointer means: at a point of the sketch the end of the only curve with two ends that ends there (see
 * `pickedEnd`); on such a curve elsewhere the place it is hit, inside it, also on an edge or a curve of the model
 * before the sketch, which the kernel takes in; on a curve that takes a bridge only at its ends (all but
 * `TOUCHED_INSIDE`, e.g. a spline through points or a conic) the end nearer to that place. None for anything else.
 */
function touched(hit: SketchHit | null, lookup: SketchLookup): BridgeTouch | null {
  if (hit?.kind !== 'point' && hit?.kind !== 'curve') {
    return null;
  }
  const geometry = lookup.entity(hit.name)?.geometry;
  if (hit.kind === 'point' || (geometry && !TOUCHED_INSIDE.has(geometry.type))) {
    const end = pickedEnd(hit, lookup, () => true);
    return end ? { entity: end.entity, turn: end.turn, contact: { type: 'end', point: end.end } } : null;
  }
  const outside = lookup.outside(hit.name);
  return (geometry && hasTwoEnds(geometry)) || (outside && 'closed' in outside && !outside.closed)
    ? { entity: hit.name, turn: hit.turn, contact: { type: 'near', at: hit.position } }
    : null;
}

/**
 * Whether two contacts are the same end of the same curve on the same turn; two places inside a curve are never the
 * same, and an end and its copy on another turn lie apart.
 */
function sameEnd(a: BridgeTouch, b: BridgeTouch): boolean {
  return (
    a.entity === b.entity &&
    a.turn === b.turn &&
    a.contact.type === 'end' &&
    b.contact.type === 'end' &&
    a.contact.point === b.contact.point
  );
}

/** The second contact of a bridge the pointer means, other than the first end; none before the first is picked. */
function secondTouch(first: BridgeTouch | null, hit: SketchHit | null, lookup: SketchLookup): BridgeTouch | null {
  if (first === null) {
    return null;
  }
  const touch = touched(hit, lookup);
  return touch && !sameEnd(touch, first) ? touch : null;
}

/**
 * A contact of a bridge with the options of the page for it, as the operation takes it: with the copy of the curve on
 * its turn, so that the bridge lies where it is drawn.
 */
function bridgeEndSpec({ entity, turn, contact }: BridgeTouch, { continuity, tension, flip }: BridgeEndOptions) {
  return {
    curve: turned(named(entity), turn),
    contact:
      contact.type === 'end'
        ? { type: 'end' as const, point: turned(named(contact.point), turn) }
        : { type: 'near' as const, position: [...contact.at] as [number, number, number], flip },
    continuity,
    tension,
  };
}

/** The batch of the bridge between the two picked contacts, with the options of the page; none before both are known. */
function bridgeBatch({ first, second }: BridgeState, context: ToolContext): SketchBatch | null {
  if (first === null || second === null) {
    return null;
  }
  const [firstOptions, secondOptions] = context.bridgeEnds;
  const batch = new SketchBatch();
  batch.add({ type: 'bridge', ends: [bridgeEndSpec(first, firstOptions), bridgeEndSpec(second, secondOptions)] });
  return batch;
}

/**
 * Bridges two curves of the sketch: the first click picks a contact on a curve with two ends (see `touched`: an end
 * point, or a place inside it), the second click the other, with a preview of the kernel of the bridge to the contact
 * under the pointer; the second click makes the bridge with the continuity, the tension and the flip of each end that
 * the page sets, and the tool is ready for the next. The kernel decides which curves take which continuity and refuses
 * the others. A click on the first end again, or on nothing, picks nothing. Escape drops the first contact, then the
 * tool.
 */
export const BRIDGE_TOOL: SketchTool<BridgeState> = {
  id: 'bridge',
  initial: () => NO_BRIDGE,
  handle(state, event, context): ToolStep<BridgeState> {
    switch (event.type) {
      case 'escape':
        return { state: NO_BRIDGE, effects: state.first ? [] : [{ type: 'exitTool' }] };
      case 'applied':
        return { state: NO_BRIDGE, effects: [] };
      case 'move':
        return { state: { ...state, second: secondTouch(state.first, event.input.hit, context.lookup) }, effects: [] };
      case 'down': {
        const { hit } = event.input;
        if (state.first === null) {
          return { state: { first: touched(hit, context.lookup), second: null }, effects: [] };
        }
        const next = { ...state, second: secondTouch(state.first, hit, context.lookup) };
        const batch = bridgeBatch(next, context);
        return { state: next, effects: batch ? [send(batch)] : [] };
      }
      case 'up':
      case 'doubleClick':
      case 'enter':
      case 'refused':
      case 'candidates':
        return { state, effects: [] };
    }
  },
  draft: (state, _cursor, context) => bridgeBatch(state, context),
  preview: ({ first }) =>
    first
      ? {
          ...NO_PREVIEW,
          picked: first.contact.type === 'end' ? [first.entity, first.contact.point] : [first.entity],
        }
      : NO_PREVIEW,
  anchor: () => null,
  marksSnap: () => false,
  revised: (state, lookup) =>
    state.first && (lookup.entity(state.first.entity) || lookup.outside(state.first.entity)) ? state : NO_BRIDGE,
  back: ({ first }) => first && NO_BRIDGE,
};

/** The state of the dimension tool. */
export interface DimensionState {
  /** The points and entities picked so far, at most two, each as found on its turn. */
  readonly picks: readonly Seen[];
  /** The kernel's dimensions for the picks; none while they are measured. */
  readonly candidates: readonly Candidate[];
  /** Where the pointer is, in the sketch's coordinates. */
  readonly cursor: SketchPosition | null;
  /** Where a dimension was placed, while its batch is on its way: the editor opens there once it is applied. */
  readonly placed: ScreenPoint | null;
}

const NO_PICKS: DimensionState = { picks: [], candidates: [], cursor: null, placed: null };

/**
 * What the dimension tool takes over from the selection: the one or two points and curves it is, of the sketch or outside
 * it, each on the main turn; nothing if the selection holds anything else or more.
 */
function selectedPicks({ selection, lookup }: ToolContext): readonly Seen[] {
  const measurable = (name: NameId) => {
    const object = lookup.outside(name);
    return object === null
      ? lookup.point(name) !== null || isCurveEntity(lookup, name)
      : outsideKind(object, lookup.sketch.space) !== null;
  };
  return selection.length <= 2 && selection.every(measurable) ? selection.map((name) => ({ name, turn: 0 })) : [];
}

/**
 * The smart dimension. A click on a point, a line, a circle or an arc picks it (two at most), of the sketch or of the
 * model before it (a vertex or an edge, whose reference geometry the kernel takes in), on the turn it is found on (its
 * copy there, which the kernel measures and the dimension names); the kernel offers the
 * dimensions the picks allow, and the one the pointer points at is shown with its label at the pointer (see
 * `chooseCandidate`). A click beside the geometry, on a pick again, or any click after two picks places it with the
 * value it measures, which changes nothing, and opens the editor of its value. One or two such objects selected when the
 * tool is chosen are its first picks (see `selectedPicks`). Escape drops the picks, then the tool.
 */
export const DIMENSION_TOOL: SketchTool<DimensionState> = {
  id: 'dimension',
  initial: () => NO_PICKS,
  begin(context) {
    const picks = selectedPicks(context);
    return picks.length === 0
      ? { state: NO_PICKS, effects: [] }
      : {
          state: { ...NO_PICKS, picks },
          effects: [
            { type: 'select', names: [], toggle: false },
            { type: 'measure', picks },
          ],
        };
  },
  handle(state, event, context): ToolStep<DimensionState> {
    switch (event.type) {
      case 'escape':
        return state.picks.length > 0
          ? { state: NO_PICKS, effects: [] }
          : { state: NO_PICKS, effects: [{ type: 'exitTool' }] };
      case 'enter':
        return { state, effects: [] };
      case 'move':
        return { state: { ...state, cursor: event.input.position }, effects: [] };
      case 'up':
      case 'doubleClick':
        return { state, effects: [] };
      case 'candidates':
        return samePicks(event.picks, state.picks)
          ? { state: { ...state, candidates: event.candidates }, effects: [] }
          : { state, effects: [] };
      case 'applied': {
        const name = event.created[0]?.[0];
        const at = state.placed;
        const constraint = name === undefined ? null : context.lookup.constraint(name)?.constraint;
        const effect = at !== null && name !== undefined && constraint && isDimension(constraint);
        return {
          state: NO_PICKS,
          effects: effect
            ? [{ type: 'dimension', draft: existingDimension(name, constraint, null), place: { kind: 'view', at } }]
            : [],
        };
      }
      case 'refused':
        return { state: NO_PICKS, effects: [] };
      case 'down': {
        const { hit, position, screen } = event.input;
        // A face or a plane takes no dimension.
        const pick: Seen | null =
          hit?.kind === 'point' || hit?.kind === 'curve' ? { name: hit.name, turn: hit.turn } : null;
        if (pick !== null && state.picks.length < 2 && !state.picks.some((picked) => samePick(picked, pick))) {
          const picks = [...state.picks, pick];
          return {
            state: { ...state, picks, candidates: [], cursor: position },
            effects: [{ type: 'measure', picks }],
          };
        }
        const candidate = chooseCandidate(state.candidates, position);
        if (candidate === null || position === null) {
          return { state, effects: [] };
        }
        return {
          state: { ...state, placed: screen },
          effects: [{ type: 'batch', ops: placementOps(candidate, position) }],
        };
      }
    }
  },
  preview(state) {
    const candidate = state.placed === null ? chooseCandidate(state.candidates, state.cursor) : null;
    return {
      ...NO_PREVIEW,
      picked: state.picks.map(({ name }) => name),
      dimension: candidate && state.cursor && { candidate, label: state.cursor },
    };
  },
  anchor: () => null,
  // The label goes on the plane of the first candidate: all of one pick share the points or the normal it is laid by.
  labelOf: ({ candidates }) => candidates[0]?.dimension.geometry ?? null,
  marksSnap: () => false,
  // The values were measured on the sketch as it was.
  revised: () => NO_PICKS,
};

/** Whether two picks are the same object on the same turn. */
function samePick(a: Seen, b: Seen): boolean {
  return a.name === b.name && a.turn === b.turn;
}

/** Whether two lists of picks are the same, in the same order. */
function samePicks(a: readonly Seen[], b: readonly Seen[]): boolean {
  return (
    a.length === b.length &&
    a.every((pick, i) => {
      const other = b[i];
      return other !== undefined && samePick(pick, other);
    })
  );
}
