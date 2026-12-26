// The mirror tool of the sketcher: the selection is what it mirrors, a click on a line mirrors it there. What the
// kernel would make is previewed over every line. Whether a click picks the entities or the line is the state of the
// page (`MirrorPicks`), since the page says what is asked for and can go on or back.
import type { NameId } from '@purrametric/protocol';
import { named, SketchBatch, turned } from '@purrametric/store';

import { imageSources, isLine, isSource, lineUnder } from './picks';
import { isLeg, type Seen, type SketchLookup } from './sketch-model';
import { NO_PREVIEW, send, type SketchTool, type ToolContext, type ToolEffect, type ToolStep } from './tools';

/** What a click of the mirror tool picks: the entities to mirror, or the line to mirror them at. */
export type MirrorPicks = 'sources' | 'line';

/**
 * What a click picks now: what was chosen, the entities or the line; without anything to mirror always the entities,
 * e.g. after an undo took the selected ones away.
 */
export function mirrorPicks(chosen: MirrorPicks, selection: readonly NameId[], lookup: SketchLookup): MirrorPicks {
  return imageSources(selection, lookup).length === 0 ? 'sources' : chosen;
}

/** A click that added something to the selection, or took it out. */
interface SourceClick {
  readonly name: NameId;
  /** Whether it added it. */
  readonly added: boolean;
}

/** The state of the mirror tool. */
export interface MirrorState {
  /** The line under the pointer, as found on its turn, where a click would mirror; none beside a line. */
  readonly line: Seen | null;
  /** The clicks that picked what is mirrored, the last one last. What is picked itself is the selection. */
  readonly clicks: readonly SourceClick[];
}

const NOTHING_CLICKED: MirrorState = { line: null, clicks: [] };

/** What a click picks in a context (see `mirrorPicks`). */
function picksIn({ mirrorPicks: chosen, selection, lookup }: ToolContext): MirrorPicks {
  return mirrorPicks(chosen, selection, lookup);
}

/** The batch that mirrors the selection at the line under the pointer; none without a line or while entities are picked. */
function mirrorBatch(line: Seen | null, context: ToolContext): SketchBatch | null {
  if (line === null || picksIn(context) !== 'line') {
    return null;
  }
  const batch = new SketchBatch();
  batch.add({
    type: 'mirror',
    entities: imageSources(context.selection, context.lookup).map((name) => named(name)),
    line: turned(named(line.name), line.turn),
  });
  return batch;
}

/**
 * The effects that add `name` to what is mirrored, or take it out. Clicks pick entities from then on: without anything
 * to mirror the line may still be chosen, and the first pick is not followed by it.
 */
function toggled(name: NameId): readonly ToolEffect[] {
  return [
    { type: 'mirrorPicks', picks: 'sources' },
    { type: 'select', names: [name], toggle: true },
  ];
}

/**
 * Mirrors the selected entities at a line. With something to mirror selected when it is chosen, a click on a line (of
 * the sketch or of the model before it) mirrors, with a preview of the kernel over every line; the images become the
 * selection and the tool is left. Without, clicks add entities to the selection and take them out, and Enter goes on to
 * the line. Escape goes back from the line to the entities, then leaves the tool; the selection stays. An undo takes
 * back the last click on an entity, before anything of the sketch.
 */
export const MIRROR_TOOL: SketchTool<MirrorState> = {
  id: 'mirror',
  initial: () => NOTHING_CLICKED,
  begin: ({ selection, lookup }) => ({
    state: NOTHING_CLICKED,
    effects: [{ type: 'mirrorPicks', picks: mirrorPicks('line', selection, lookup) }],
  }),
  handle(state, event, context): ToolStep<MirrorState> {
    const picks = picksIn(context);
    switch (event.type) {
      case 'escape':
        return {
          state: { ...state, line: null },
          effects: [picks === 'line' ? { type: 'mirrorPicks', picks: 'sources' } : { type: 'exitTool' }],
        };
      case 'enter':
        return { state, effects: [{ type: 'mirrorPicks', picks: 'line' }] };
      case 'move':
        return { state: { ...state, line: lineUnder(event.input.hit, context.lookup) }, effects: [] };
      case 'down': {
        const { hit } = event.input;
        if (picks === 'line') {
          const line = lineUnder(hit, context.lookup);
          const batch = mirrorBatch(line, context);
          return { state: { ...state, line }, effects: batch ? [send(batch)] : [] };
        }
        const name = hit?.kind === 'curve' || hit?.kind === 'point' ? hit.name : null;
        if (name === null || imageSources([name], context.lookup).length === 0) {
          return { state, effects: [] };
        }
        const click = { name, added: !context.selection.includes(name) };
        return { state: { ...state, clicks: [...state.clicks, click] }, effects: toggled(name) };
      }
      case 'applied': {
        const images = (event.created[0] ?? []).filter((name) => {
          const entity = context.lookup.entity(name);
          return entity !== null && !isLeg(entity, context.lookup.sketch);
        });
        return {
          state: NOTHING_CLICKED,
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
  draft: ({ line }, _cursor, context) => mirrorBatch(line, context),
  preview: ({ line }) => (line ? { ...NO_PREVIEW, picked: [line.name] } : NO_PREVIEW),
  anchor: () => null,
  marksSnap: () => false,
  prefers: (_, context) => {
    const takes = picksIn(context) === 'line' ? isLine : isSource;
    return (name) => takes(name, context.lookup);
  },
  back: ({ clicks }) => (clicks.length > 0 ? { line: null, clicks: clicks.slice(0, -1) } : null),
  undone({ clicks }, { selection }) {
    const click = clicks.at(-1);
    // What was taken out on the page since, or selected again, stays as it is.
    return click && selection.includes(click.name) === click.added ? toggled(click.name) : [];
  },
  // The pointer that rests is taken again in the sketch as it is now.
  revised: ({ clicks }, lookup) => ({ line: null, clicks: clicks.filter(({ name }) => lookup.entity(name) !== null) }),
};
