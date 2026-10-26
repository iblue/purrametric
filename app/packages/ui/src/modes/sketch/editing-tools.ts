// The tools that work on what exists: selecting and dragging, trimming, and dimensioning.
import type { NameId } from '@purrametric/protocol';
import type { ScreenPoint } from '@purrametric/viewer/api';

import { named, SketchBatch } from '@purrametric/store';

import { type DimensionPick, dimensionFor, existingDimension, isDimension } from './dimensions';
import type { SketchLookup } from './sketch-model';
import type { SketchHit } from './snap';
import { NO_PREVIEW, send, type SketchTool, type ToolEffect, type ToolStep } from './tools';

/**
 * How far in pixels the pointer must move with the button held before a press on a point becomes a drag, so that a
 * slightly shaky click still selects instead of moving the point.
 */
export const DRAG_START_PX = 3;

/** The state of the selection tool: a point pressed, and whether it is being dragged. */
export interface SelectState {
  readonly pressed: { readonly point: NameId; readonly at: ScreenPoint } | null;
  readonly dragging: boolean;
}

const RELEASED: SelectState = { pressed: null, dragging: false };

/** The name a hit stands for in the selection. */
function hitName(hit: SketchHit): NameId {
  return hit.kind === 'label' ? hit.constraint : hit.name;
}

/** The effect that lets the user change the value of an existing dimension. */
function editDimension(constraint: NameId, lookup: SketchLookup, at: ScreenPoint): ToolEffect | null {
  const spec = lookup.constraint(constraint)?.constraint;
  if (!spec || !isDimension(spec)) {
    return null;
  }
  return { type: 'dimension', draft: existingDimension(constraint, spec), at };
}

/**
 * Selects points, entities and constraints (their labels), extends the selection with a modifier, and drags points:
 * the kernel solves the sketch with the point pulled towards the pointer. A double click on a dimension's label edits
 * its value.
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
        return { state, effects: [] };
      case 'down': {
        const { hit, toggle, screen } = event.input;
        if (!hit) {
          return { state: RELEASED, effects: toggle ? [] : [{ type: 'select', names: [], toggle: false }] };
        }
        const pressed = hit.kind === 'point' ? { point: hit.name, at: screen } : null;
        return { state: { pressed, dragging: false }, effects: [{ type: 'select', names: [hitName(hit)], toggle }] };
      }
      case 'move': {
        const { pressed } = state;
        const { position, screen } = event.input;
        if (!pressed || !position) {
          return { state, effects: [] };
        }
        const dragging = state.dragging || Math.hypot(screen.x - pressed.at.x, screen.y - pressed.at.y) > DRAG_START_PX;
        return {
          state: { pressed, dragging },
          effects: dragging ? [{ type: 'drag', point: pressed.point, target: position }] : [],
        };
      }
      case 'up':
        return { state: RELEASED, effects: state.dragging ? [{ type: 'endDrag' }] : [] };
      case 'doubleClick': {
        const { hit, screen } = event.input;
        const effect = hit?.kind === 'label' ? editDimension(hit.constraint, context.lookup, screen) : null;
        return { state: RELEASED, effects: effect ? [effect] : [] };
      }
    }
  },
  preview: () => NO_PREVIEW,
  anchor: () => null,
};

/** Trims the entity under the pointer: the kernel removes the piece between its intersections nearest the click. */
export const TRIM_TOOL: SketchTool<null> = {
  id: 'trim',
  initial: () => null,
  handle(state, event) {
    if (event.type === 'escape') {
      return { state, effects: [{ type: 'exitTool' }] };
    }
    if (event.type !== 'down' || event.input.hit?.kind !== 'curve') {
      return { state, effects: [] };
    }
    const { name, position } = event.input.hit;
    const batch = new SketchBatch();
    batch.add({ type: 'trim', entity: named(name), pick: position });
    return { state, effects: [send(batch)] };
  },
  preview: () => NO_PREVIEW,
  anchor: () => null,
};

/** The state of the dimension tool: the points and entities picked so far. */
export interface DimensionState {
  readonly picks: readonly DimensionPick[];
}

const NO_PICKS: DimensionState = { picks: [] };

/** The effect for a pick that makes a dimension, or none. */
function dimensionEffect(
  picks: readonly DimensionPick[],
  lookup: SketchLookup,
  complete: boolean,
  at: ScreenPoint,
): ToolEffect | null {
  const draft = dimensionFor(picks, lookup, complete);
  return draft && { type: 'dimension', draft, at };
}

/**
 * Dimensions what is picked: a circle's diameter or an arc's radius at once; a line's length on a click beside it
 ; the distance of two points or of a point and a line; the angle of two lines, or their distance when
 * they are parallel. The value is then typed in an editor.
 */
export const DIMENSION_TOOL: SketchTool<DimensionState> = {
  id: 'dimension',
  initial: () => NO_PICKS,
  handle(state, event, context): ToolStep<DimensionState> {
    if (event.type === 'escape') {
      return state.picks.length > 0
        ? { state: NO_PICKS, effects: [] }
        : { state: NO_PICKS, effects: [{ type: 'exitTool' }] };
    }
    if (event.type === 'enter') {
      return { state: NO_PICKS, effects: [] };
    }
    if (event.type !== 'down') {
      return { state, effects: [] };
    }
    const { hit, screen } = event.input;
    if (!hit || hit.kind === 'label') {
      const effect = dimensionEffect(state.picks, context.lookup, true, screen);
      return { state: NO_PICKS, effects: effect ? [effect] : [] };
    }
    const pick: DimensionPick =
      hit.kind === 'point' ? { kind: 'point', name: hit.name } : { kind: 'entity', name: hit.name };
    if (state.picks.some((picked) => picked.name === pick.name)) {
      return { state, effects: [] };
    }
    const picks = [...state.picks, pick];
    const effect = dimensionEffect(picks, context.lookup, false, screen);
    if (effect) {
      return { state: NO_PICKS, effects: [effect] };
    }
    return { state: picks.length >= 2 ? NO_PICKS : { picks }, effects: [] };
  },
  preview: (state) => ({ ...NO_PREVIEW, picked: state.picks.map((pick) => pick.name) }),
  anchor: () => null,
};
