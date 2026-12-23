// The mirror tool of the sketcher: the selection is what it mirrors, a click on a line mirrors it there. What the
// kernel would make is previewed over every line. Whether a click picks the entities or the line is the state of the
// page (`MirrorPicks`), since the page says what is asked for and can go on or back.
import type { NameId } from '@purrametric/protocol';
import { named, SketchBatch, turned } from '@purrametric/store';

import { isLeg, outsideKind, type Seen, type SketchLookup } from './sketch-model';
import type { SketchHit } from './snap';
import { NO_PREVIEW, send, type SketchTool, type ToolContext, type ToolStep } from './tools';

/** What a click of the mirror tool picks: the entities to mirror, or the line to mirror them at. */
export type MirrorPicks = 'sources' | 'line';

/**
 * What the mirror tool can mirror of the named objects, each once, in their order: the entities of the sketch, for a
 * point the point entity on it, and curves outside the sketch, which the kernel refuses with what to do instead. A bare
 * point, a constraint, a derivation and a face are nothing to mirror.
 *
 * # Cost
 * O(names · entities) in the worst case, of points without an entity.
 */
export function mirrorSources(names: readonly NameId[], lookup: SketchLookup): readonly NameId[] {
  const sources = new Set<NameId>();
  for (const name of names) {
    if (lookup.entity(name)) {
      sources.add(name);
    } else if (lookup.point(name)) {
      const entity = lookup.sketch.entities.find(
        ({ geometry }) => geometry.type === 'point' && geometry.point === name,
      );
      if (entity) {
        sources.add(entity.name);
      }
    } else {
      const object = lookup.outside(name);
      if (object?.kind === 'edge' || object?.kind === 'sketchCurve') {
        sources.add(name);
      }
    }
  }
  return [...sources];
}

/**
 * What a click picks now: what was chosen, the entities or the line; without anything to mirror always the entities,
 * e.g. after an undo took the selected ones away.
 */
export function mirrorPicks(chosen: MirrorPicks, selection: readonly NameId[], lookup: SketchLookup): MirrorPicks {
  return mirrorSources(selection, lookup).length === 0 ? 'sources' : chosen;
}

/** The state of the mirror tool. */
export interface MirrorState {
  /** The line under the pointer, as found on its turn, where a click would mirror; none beside a line. */
  readonly line: Seen | null;
  /**
   * Whether the images are made and the tool is left: a click made before that was seen, e.g. the second of a double
   * click on the line, means nothing any more, as the images are the selection now.
   */
  readonly done: boolean;
}

const NO_LINE: MirrorState = { line: null, done: false };

/** The line under the pointer: one of the sketch, or an edge or a curve outside it that is a line; none for others. */
function lineUnder(hit: SketchHit | null, lookup: SketchLookup): Seen | null {
  if (hit?.kind !== 'curve') {
    return null;
  }
  const outside = lookup.outside(hit.name);
  const straight = outside
    ? outsideKind(outside, lookup.sketch.space) === 'line'
    : lookup.entity(hit.name)?.geometry.type === 'line';
  return straight ? { name: hit.name, turn: hit.turn } : null;
}

/** What a click picks in a context (see `mirrorPicks`). */
function picksIn({ mirrorPicks: chosen, selection, lookup }: ToolContext): MirrorPicks {
  return mirrorPicks(chosen, selection, lookup);
}

/** The batch that mirrors the selection at the line under the pointer; none without a line or while entities are picked. */
function mirrorBatch({ line }: MirrorState, context: ToolContext): SketchBatch | null {
  if (line === null || picksIn(context) !== 'line') {
    return null;
  }
  const batch = new SketchBatch();
  batch.add({
    type: 'mirror',
    entities: mirrorSources(context.selection, context.lookup).map((name) => named(name)),
    line: turned(named(line.name), line.turn),
  });
  return batch;
}

/**
 * Mirrors the selected entities at a line. With something to mirror selected when it is chosen, a click on a line (of
 * the sketch or of the model before it) mirrors, with a preview of the kernel over every line; the images become the
 * selection and the tool is left. Without, clicks add entities to the selection and take them out, and Enter goes on to
 * the line. Escape goes back from the line to the entities, then leaves the tool; the selection stays.
 */
export const MIRROR_TOOL: SketchTool<MirrorState> = {
  id: 'mirror',
  initial: () => NO_LINE,
  begin: ({ selection, lookup }) => ({
    state: NO_LINE,
    effects: [{ type: 'mirrorPicks', picks: mirrorPicks('line', selection, lookup) }],
  }),
  handle(state, event, context): ToolStep<MirrorState> {
    if (state.done) {
      return { state, effects: [] };
    }
    const picks = picksIn(context);
    switch (event.type) {
      case 'escape':
        return {
          state: NO_LINE,
          effects: [picks === 'line' ? { type: 'mirrorPicks', picks: 'sources' } : { type: 'exitTool' }],
        };
      case 'enter':
        return { state, effects: [{ type: 'mirrorPicks', picks: 'line' }] };
      case 'move':
        return { state: { ...state, line: lineUnder(event.input.hit, context.lookup) }, effects: [] };
      case 'down': {
        const { hit } = event.input;
        if (picks === 'line') {
          const next = { ...state, line: lineUnder(hit, context.lookup) };
          const batch = mirrorBatch(next, context);
          return { state: next, effects: batch ? [send(batch)] : [] };
        }
        const names = hit?.kind === 'curve' || hit?.kind === 'point' ? [hit.name] : [];
        return {
          state,
          effects:
            mirrorSources(names, context.lookup).length === 0
              ? []
              : [
                  // Without anything to mirror the line may still be chosen: the first pick is not followed by it.
                  { type: 'mirrorPicks', picks: 'sources' },
                  { type: 'select', names, toggle: true },
                ],
        };
      }
      case 'applied': {
        const images = (event.created[0] ?? []).filter((name) => {
          const entity = context.lookup.entity(name);
          return entity !== null && !isLeg(entity, context.lookup.sketch);
        });
        return {
          state: { line: null, done: true },
          effects: [
            // Where only relations were missing, e.g. of a circle about the line, the sources stay selected.
            ...(images.length === 0 ? [] : [{ type: 'select', names: images, toggle: false } as const]),
            { type: 'exitTool' },
          ],
        };
      }
      case 'up':
      case 'doubleClick':
      case 'refused':
      case 'candidates':
        return { state, effects: [] };
    }
  },
  draft: (state, _cursor, context) => mirrorBatch(state, context),
  preview: ({ line }) => (line ? { ...NO_PREVIEW, picked: [line.name] } : NO_PREVIEW),
  anchor: () => null,
  marksSnap: () => false,
  // The pointer that rests is taken again in the sketch as it is now.
  revised: (state) => ({ ...state, line: null }),
};
