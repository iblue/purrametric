// The tools of the patterns of the sketch, linear, circular and along a curve: while the page of a pattern is open,
// clicks pick what its active field takes, and a click on the marker of an instance skips it or brings it back. What
// the page holds is the kernel's preview all the time, wherever the pointer is; Enter makes it.
import type { NameId, Revived, SketchPatternView, SketchView } from '@purrametric/protocol';
import type { Op } from '@purrametric/store';

import { toggledSkip } from '../../features/pattern-instances';
import type { UiState } from '../../ui-store';
import {
  changedPattern,
  existingPattern,
  firstField,
  newPattern,
  type PatternClick,
  type PatternDraft,
  patternField,
  type PatternKind,
  patternOps,
  revisedPattern,
  withoutClick,
} from './pattern-draft';
import { imageSources } from './picks';
import type { SketchLookup } from './sketch-model';
import {
  NO_PREVIEW,
  type SketchTool,
  type SketchToolId,
  type ToolContext,
  type ToolEffect,
  type ToolEvent,
  type ToolStep,
} from './tools';

/** The tool whose page is that of the patterns of a kind. */
const TOOLS = {
  linear: 'linearPattern',
  circular: 'circularPattern',
  curve: 'curvePattern',
} as const satisfies { readonly [K in PatternKind]: SketchToolId };

/** The kind of a pattern as its page tells them apart, by the layout the sketch reports. */
const KINDS = {
  linear: 'linear',
  circular: 'circular',
  circularAboutLine: 'circular',
  alongCurve: 'curve',
} as const satisfies { readonly [K in SketchPatternView['layout']['type']]: PatternKind };

/** Whether `tool` is one that holds a pattern (see `UiState.sketchPattern`). */
export function isPatternTool(tool: SketchToolId): boolean {
  return tool === TOOLS.linear || tool === TOOLS.circular || tool === TOOLS.curve;
}

/**
 * The change of the UI's state that chooses the tool of the pattern `name` of the sketch, which then opens its page;
 * none for a name of no pattern.
 */
export function openingPattern(
  name: NameId,
  { patterns }: Pick<Revived<SketchView>, 'patterns'>,
): Pick<UiState, 'sketchTool' | 'editedPattern' | 'dimension'> | null {
  const view = patterns.find((pattern) => pattern.name === name);
  return view ? { sketchTool: TOOLS[KINDS[view.layout.type]], editedPattern: name, dimension: null } : null;
}

/**
 * The pattern whose page shows: that of the tool that is chosen. None once the user chose another tool, also while the
 * tool of the pattern still takes what was done before (see `UiState.sketchPattern`).
 */
export function patternOnPage({
  sketchTool,
  sketchPattern,
}: Pick<UiState, 'sketchTool' | 'sketchPattern'>): PatternDraft | null {
  return sketchPattern !== null && TOOLS[sketchPattern.layout.kind] === sketchTool ? sketchPattern : null;
}

/**
 * What a pattern repeats that the sketch still has: it is selected again once the page closes, as it was when the page
 * opened, so that a tool chosen instead begins with it.
 */
export function seedsThere({ seeds }: PatternDraft, lookup: SketchLookup): readonly NameId[] {
  return seeds.filter((name) => lookup.entity(name) !== null);
}

/** Leaves the page. */
function left(draft: PatternDraft, { lookup }: ToolContext): readonly ToolEffect[] {
  return [{ type: 'select', names: seedsThere(draft, lookup), toggle: false }, { type: 'exitTool' }];
}

/**
 * The clicks whose picks the page holds, the last one last. The pattern itself is the state of the page, which changes
 * it as well.
 */
type PatternClicks = readonly PatternClick[];

const NO_CLICKS: PatternClicks = [];

/** The step of the tool as it begins, before any click. */
function opened(effects: readonly ToolEffect[]): ToolStep<PatternClicks> {
  return { state: NO_CLICKS, effects };
}

/**
 * The pattern after a press of the pointer: an instance skipped or brought back, or an object picked; none if nothing.
 */
function pressed(draft: PatternDraft, event: ToolEvent, context: ToolContext): PatternDraft | null {
  if (event.type !== 'down') {
    return null;
  }
  const { instance } = event.input;
  return instance
    ? changedPattern(draft, { skipped: toggledSkip(draft.skipped, instance) })
    : (patternField(draft, context.activeField)?.pick(draft, event.input, context.lookup) ?? null);
}

/** The operations that the page of the pattern holds ready; none without one, and for a pattern left as it is. */
function ready(draft: PatternDraft | null): readonly Op[] | null {
  return draft !== null && (draft.pattern === null || draft.changed) ? patternOps(draft) : null;
}

/**
 * The tool that opens the page of a pattern of the kind and works for it. It begins with the selected entities as what
 * is repeated, or with the pattern that exists it was chosen for, and then no field takes the clicks until the user
 * activates one. Enter, or OK on the page, makes the pattern as one step of the history; Escape, or Cancel, drops it.
 */
export function patternTool(kind: PatternKind): SketchTool<PatternClicks> {
  return {
    id: TOOLS[kind],
    initial: () => NO_CLICKS,
    begin({ editedPattern, selection, lookup }) {
      const edited = lookup.sketch.patterns.find(({ name }) => name === editedPattern);
      if (editedPattern !== null && !edited) {
        // It went before the tool began, e.g. by an undo.
        return opened([{ type: 'exitTool' }]);
      }
      const draft = edited
        ? existingPattern(edited, lookup)
        : newPattern(kind, imageSources(selection, lookup), lookup);
      return opened([
        { type: 'select', names: [], toggle: false },
        { type: 'pattern', draft, field: edited ? null : firstField(draft) },
      ]);
    },
    handle(clicks, event, context) {
      const draft = context.pattern;
      const still = (effects: readonly ToolEffect[]): ToolStep<PatternClicks> => ({ state: clicks, effects });
      if (draft === null) {
        return still(event.type === 'escape' ? [{ type: 'exitTool' }] : []);
      }
      switch (event.type) {
        case 'escape':
        case 'applied':
          return still(left(draft, context));
        case 'enter': {
          if (draft.pattern !== null && !draft.changed) {
            return still(left(draft, context));
          }
          const ops = ready(draft);
          return still(ops ? [{ type: 'batch', ops }] : []);
        }
        case 'down': {
          const next = pressed(draft, event, context);
          return next
            ? {
                state: [...clicks, { before: draft, after: next }],
                effects: [{ type: 'pattern', draft: next, field: context.activeField }],
              }
            : still([]);
        }
        case 'move':
        case 'up':
        case 'doubleClick':
        case 'refused':
        case 'candidates':
          return still([]);
      }
    },
    // Before the tool begins the pattern is that of the tool before it.
    pending: ({ pattern }) => (pattern?.layout.kind === kind ? ready(pattern) : null),
    preview: () => NO_PREVIEW,
    anchor: () => null,
    marksSnap: () => false,
    back: (clicks) => (clicks.length > 0 ? clicks.slice(0, -1) : null),
    undone(clicks, { pattern, activeField }) {
      const click = clicks.at(-1);
      return pattern && click ? [{ type: 'pattern', draft: withoutClick(pattern, click), field: activeField }] : [];
    },
    // The page reads a pattern that exists from the sketch again (see `revisedPattern`), without what was clicked.
    revised: (clicks, lookup) =>
      clicks.flatMap(({ before, after }) => {
        const [was, became] = [before, after].map((draft) =>
          draft.pattern === null ? revisedPattern(draft, lookup) : null,
        );
        return was && became ? [{ before: was, after: became }] : [];
      }),
    prefers(_state, { pattern, activeField, lookup }) {
      const takes = pattern && patternField(pattern, activeField)?.takes;
      return takes ? (name) => takes(name, lookup) : null;
    },
  };
}
