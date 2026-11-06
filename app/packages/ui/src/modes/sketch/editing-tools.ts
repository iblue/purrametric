// The tools that work on what exists: selecting and dragging, trimming, and dimensioning.
import type { NameId } from '@purrametric/protocol';
import { named, SketchBatch, type SketchPosition } from '@purrametric/store';
import { type ScreenPoint, staysClick } from '@purrametric/viewer/api';

import {
  type Candidate,
  chooseCandidate,
  existingDimension,
  existingOffsetDraft,
  isDimension,
  OFFSET_PAGE,
  placementOps,
} from './dimensions';
import { onPlane, sub } from './planar';
import { entityPoints, type SketchLookup } from './sketch-model';
import type { SketchHit, Snap } from './snap';
import { NO_PREVIEW, send, type SketchTool, snapPoint, type ToolEffect, type ToolStep } from './tools';

/**
 * What the selection tool pressed: a point or an entity, which a drag moves (from the position it was grabbed at), or
 * a dimension's label, which a drag places.
 */
type Pressed =
  | { readonly kind: 'point'; readonly point: NameId; readonly at: ScreenPoint }
  | { readonly kind: 'curve'; readonly entity: NameId; readonly grab: SketchPosition; readonly at: ScreenPoint }
  | { readonly kind: 'label'; readonly constraint: NameId; readonly at: ScreenPoint };

/** The state of the selection tool: what is pressed, whether it is being dragged, and where a dragged label is. */
export interface SelectState {
  readonly pressed: Pressed | null;
  readonly dragging: boolean;
  /** Where the dragged label is, in the sketch's coordinates. */
  readonly label: SketchPosition | null;
}

const RELEASED: SelectState = { pressed: null, dragging: false, label: null };

/** The name a hit stands for in the selection. */
function hitName(hit: SketchHit): NameId {
  return hit.kind === 'label' ? hit.constraint : hit.name;
}

/**
 * What pressing a hit lets the selection tool drag, or none for an object of the model before the sketch, which can
 * only be selected.
 */
function pressedOf(hit: SketchHit, lookup: SketchLookup, at: ScreenPoint): Pressed | null {
  switch (hit.kind) {
    case 'label':
      return { kind: 'label', constraint: hit.constraint, at };
    case 'face':
      return null;
    case 'point':
      return lookup.point(hit.name) ? { kind: 'point', point: hit.name, at } : null;
    case 'curve':
      return lookup.entity(hit.name) ? { kind: 'curve', entity: hit.name, grab: hit.position, at } : null;
  }
}

/** The batch of what a point let go at a snap means, or none if it means nothing. */
function letGo(point: NameId, snapped: Snap | null): ToolEffect | null {
  if (!snapped) {
    return null;
  }
  const batch = new SketchBatch();
  snapPoint(point, snapped, batch);
  return batch.ops.length > 0 ? send(batch) : null;
}

/**
 * What a dragged point must not snap to: itself, the entities on it, and the other points of those, which it would
 * collapse them onto.
 */
function hangingOn(point: NameId, lookup: SketchLookup): ReadonlySet<NameId> {
  const names = new Set<NameId>([point]);
  for (const { name, geometry } of lookup.sketch.entities) {
    const points = entityPoints(geometry);
    if (points.includes(point)) {
      names.add(name);
      for (const other of points) {
        names.add(other);
      }
    }
  }
  return names;
}

/** The effect that lets the user change the value of an existing dimension. */
function editDimension(constraint: NameId, lookup: SketchLookup, at: ScreenPoint): ToolEffect | null {
  const spec = lookup.constraint(constraint)?.constraint;
  if (!spec || !isDimension(spec)) {
    return null;
  }
  return { type: 'dimension', draft: existingDimension(constraint, spec), place: { kind: 'view', at } };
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

/** The batch that places a dimension's label at a position of the sketch, or none for a constraint of no dimension. */
function moveLabel(constraint: NameId, label: SketchPosition, lookup: SketchLookup): ToolEffect | null {
  const anchor = lookup.constraint(constraint)?.dimension?.anchor;
  if (anchor === undefined) {
    return null;
  }
  const batch = new SketchBatch();
  batch.add({ type: 'setLabel', constraint: named(constraint), label: sub(onPlane(label), anchor) });
  return send(batch);
}

/**
 * Selects points, entities and constraints (their labels) and objects of the model before the sketch, extends the
 * selection with a modifier, and drags: a point (the kernel solves the sketch with the point pulled towards the
 * pointer), an entity (a line moves with the pointer, a circle or arc takes the radius out to it), or a dimension's
 * label (placed where it is let go). A double click on a dimension's label edits its value.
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
          state: { pressed: pressedOf(hit, context.lookup, screen), dragging: false, label: null },
          effects: [{ type: 'select', names: [hitName(hit)], toggle }],
        };
      }
      case 'move': {
        const { pressed } = state;
        const { position, screen } = event.input;
        if (!pressed || !position) {
          return { state, effects: [] };
        }
        // A slightly shaky click on a point still selects it instead of moving it.
        const dragging = state.dragging || !staysClick(pressed.at, screen);
        const next = { pressed, dragging, label: null };
        switch (pressed.kind) {
          case 'label':
            return { state: { ...next, label: dragging ? position : null }, effects: [] };
          case 'point': {
            const target = event.input.snap?.position ?? position;
            return { state: next, effects: dragging ? [{ type: 'drag', point: pressed.point, target }] : [] };
          }
          case 'curve':
            return {
              state: next,
              effects: dragging
                ? [{ type: 'dragEntity', entity: pressed.entity, grab: pressed.grab, target: position }]
                : [],
            };
        }
      }
      case 'up': {
        const { pressed, label } = state;
        if (!state.dragging || !pressed) {
          return { state: RELEASED, effects: [] };
        }
        if (pressed.kind !== 'label') {
          const relations = pressed.kind === 'point' ? letGo(pressed.point, event.input.snap) : null;
          return { state: RELEASED, effects: [{ type: 'endDrag' }, ...(relations ? [relations] : [])] };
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
              ? editOffset(hit.name, context.lookup)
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
  excluded: ({ pressed }, lookup) => (pressed?.kind === 'point' ? hangingOn(pressed.point, lookup) : new Set()),
  // Only a dragged point is placed by what the pointer snaps to.
  marksSnap: ({ pressed, dragging }) => pressed?.kind === 'point' && dragging,
};

/**
 * Trims the entity of the sketch under the pointer: the kernel removes the piece between its intersections nearest the
 * click. An edge of the model is no entity to trim.
 */
export const TRIM_TOOL: SketchTool<null> = {
  id: 'trim',
  initial: () => null,
  handle(state, event, context) {
    if (event.type === 'escape') {
      return { state, effects: [{ type: 'exitTool' }] };
    }
    if (event.type !== 'down' || event.input.hit?.kind !== 'curve' || !context.lookup.entity(event.input.hit.name)) {
      return { state, effects: [] };
    }
    const { name, position } = event.input.hit;
    const batch = new SketchBatch();
    batch.add({ type: 'trim', entity: named(name), pick: position });
    return { state, effects: [send(batch)] };
  },
  preview: () => NO_PREVIEW,
  anchor: () => null,
  marksSnap: () => false,
};

/** The state of the dimension tool. */
export interface DimensionState {
  /** The points and entities picked so far, at most two. */
  readonly picks: readonly NameId[];
  /** The kernel's dimensions for the picks; none while they are measured. */
  readonly candidates: readonly Candidate[];
  /** Where the pointer is, in the sketch's coordinates. */
  readonly cursor: SketchPosition | null;
  /** Where a dimension was placed, while its batch is on its way: the editor opens there once it is applied. */
  readonly placed: ScreenPoint | null;
}

const NO_PICKS: DimensionState = { picks: [], candidates: [], cursor: null, placed: null };

/**
 * The smart dimension. A click on a point, a line, a circle or an arc picks it (two at most), of the sketch or of the
 * model before it (a vertex or an edge, whose reference geometry the kernel takes in); the kernel offers the
 * dimensions the picks allow, and the one the pointer points at is shown with its label at the pointer (see
 * `chooseCandidate`). A click beside the geometry, on a pick again, or any click after two picks places it with the
 * value it measures, which changes nothing, and opens the editor of its value. Escape drops the picks, then the tool.
 */
export const DIMENSION_TOOL: SketchTool<DimensionState> = {
  id: 'dimension',
  initial: () => NO_PICKS,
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
            ? [{ type: 'dimension', draft: existingDimension(name, constraint), place: { kind: 'view', at } }]
            : [],
        };
      }
      case 'refused':
        return { state: NO_PICKS, effects: [] };
      case 'down': {
        const { hit, position, screen } = event.input;
        const name = hit === null || hit.kind === 'label' || hit.kind === 'face' ? null : hit.name;
        if (name !== null && state.picks.length < 2 && !state.picks.includes(name)) {
          const picks = [...state.picks, name];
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
      picked: state.picks,
      dimension: candidate && state.cursor && { candidate, label: state.cursor },
    };
  },
  anchor: () => null,
  marksSnap: () => false,
};

/** Whether two picks are the same, in the same order. */
function samePicks(a: readonly NameId[], b: readonly NameId[]): boolean {
  return a.length === b.length && a.every((name, i) => name === b[i]);
}
