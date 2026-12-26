// The steps of the open page of a feature: what its parameters were before each change the user made, so that a change
// can be taken back while the page is open. The history of the part knows nothing of them: it takes the feature as one
// step once the page is confirmed. A drag is one step, and so is a number typed character by character.
import type { FeatureDraft, Spec } from './mode';

/** What a step of a page holds: all of the draft that the user set. */
export type DraftStep = Pick<FeatureDraft, 'spec' | 'expressions' | 'awaiting' | 'previewable' | 'picks'>;

/** The steps of the open page. */
export interface DraftHistory {
  /** What the draft was before each change, the oldest first. */
  readonly past: readonly DraftStep[];
  /** What the draft was before each step taken back, the one taken back last at the end. */
  readonly future: readonly DraftStep[];
}

/** The history of a page just opened, and without a page. */
export const EMPTY_DRAFT_HISTORY: DraftHistory = { past: [], future: [] };

/**
 * How long after a change another one of the same parameters belongs to the same step, in ms: longer than between two
 * characters typed (about 0.2 s), shorter than between two clicks on different things.
 */
export const TYPING_MS = 500;

/** The step of `draft`: what the user set in it. */
function stepOf({ spec, expressions, awaiting, previewable, picks }: FeatureDraft): DraftStep {
  return { spec, expressions, awaiting, previewable, ...(picks !== undefined && { picks }) };
}

/** Whether a step holds what `draft` holds, so that going to it would show nothing. */
function isShown(step: DraftStep, draft: FeatureDraft): boolean {
  return step.spec === draft.spec && step.expressions === draft.expressions && step.awaiting === draft.awaiting;
}

/** The names of the parameters in which two parameters of features differ, by identity. */
function changedKeys(before: Spec, after: Spec): string {
  const old = new Map<string, unknown>(Object.entries(before));
  return Object.entries(after)
    .filter(([key, value]) => old.get(key) !== value)
    .map(([key]) => key)
    .join();
}

/**
 * The history after `draft` changed to other parameters: with `draft` as the last step to go back to, nothing to go
 * forward to.
 *
 * # Preconditions
 * None.
 */
export function withStep(history: DraftHistory, draft: FeatureDraft): DraftHistory {
  return { past: [...history.past, stepOf(draft)], future: [] };
}

/** Where a page goes when a step is taken back or made again: the draft and its history then. */
export interface DraftMove {
  readonly draft: FeatureDraft;
  readonly history: DraftHistory;
}

/** `draft` with what the last of `steps` holds that differs from it, and the steps before that one; none if none does. */
function moved(steps: readonly DraftStep[], draft: FeatureDraft): readonly [FeatureDraft, readonly DraftStep[]] | null {
  const at = steps.findLastIndex((step) => !isShown(step, draft));
  const step = steps[at];
  return step === undefined ? null : [{ ...draft, ...step }, steps.slice(0, at)];
}

/**
 * `draft` as it was before its last change; none without one.
 *
 * # Preconditions
 * None.
 */
export function draftBefore(history: DraftHistory, draft: FeatureDraft): DraftMove | null {
  const found = moved(history.past, draft);
  return found === null
    ? null
    : { draft: found[0], history: { past: found[1], future: [...history.future, stepOf(draft)] } };
}

/**
 * `draft` with the change taken back last made again; none without one.
 *
 * # Preconditions
 * None.
 */
export function draftAfter(history: DraftHistory, draft: FeatureDraft): DraftMove | null {
  const found = moved(history.future, draft);
  return found === null
    ? null
    : { draft: found[0], history: { past: [...history.past, stepOf(draft)], future: found[1] } };
}

/** Decides which changes of the draft of a page begin a step (see `stepRecorder`). */
export interface StepRecorder {
  /** Whether the change of the parameters `before` to `after` at the time `now` begins a step. */
  begins(before: Spec, after: Spec, now: number, dragging: boolean): boolean;
  /** The next change begins a step, whatever it changes. */
  rest(): void;
}

/**
 * A recorder of the steps of a page. A change begins a step unless it goes on with the one before: another change of the
 * same drag, or one of the same parameters within `TYPING_MS`.
 *
 * # Preconditions
 * The times passed do not run backwards.
 */
export function stepRecorder(): StepRecorder {
  let last: { readonly keys: string; readonly at: number; readonly dragging: boolean } | null = null;
  return {
    begins(before, after, now, dragging) {
      const keys = changedKeys(before, after);
      const goesOn =
        last !== null && (dragging ? last.dragging : !last.dragging && last.keys === keys && now - last.at < TYPING_MS);
      last = { keys, at: now, dragging };
      return !goesOn;
    },
    rest() {
      last = null;
    },
  };
}
