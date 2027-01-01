// Tests of the steps of the open page: where they go back and forward to, and which changes begin one.
import { describe, expect, it } from 'vitest';

import { draftAfter, draftBefore, EMPTY_DRAFT_HISTORY, stepRecorder, TYPING_MS, withStep } from './draft-history';
import type { FeatureDraft, Spec } from './mode';

/** The parameters of a planar surface on the edges `boundary`. */
function planar(...boundary: number[]): Spec {
  return { type: 'planarSurface', boundary };
}

/** A draft of a new feature of the parameters `spec`. */
function draftOf(spec: Spec): FeatureDraft {
  return {
    target: null,
    spec,
    awaiting: [],
    previewable: true,
    previewMode: 'full',
    reference: 'Main',
    preview: { status: 'none' },
    accepted: null,
    expressions: [],
  };
}

describe('the steps of a page', () => {
  const [none, one, two] = [planar(), planar(1), planar(1, 2)];

  it('go back over every change and forward again, until another change takes the way forward', () => {
    const history = withStep(withStep(EMPTY_DRAFT_HISTORY, draftOf(none)), draftOf(one));
    const back = draftBefore(history, draftOf(two));
    expect(back?.draft.spec).toBe(one);
    const first = back === null ? null : draftBefore(back.history, back.draft);
    expect(first?.draft.spec).toBe(none);
    expect(first === null ? null : draftBefore(first.history, first.draft)).toBeNull();
    const forward = first === null ? null : draftAfter(first.history, first.draft);
    expect(forward?.draft.spec).toBe(one);
    expect(forward?.history.future).toHaveLength(1);
    const changed = forward === null ? history : withStep(forward.history, forward.draft);
    expect(changed.future).toEqual([]);
    expect(changed.past).toHaveLength(2);
  });

  it('pass over a step that holds what is shown, e.g. of a change the kernel refused', () => {
    const history = withStep(withStep(EMPTY_DRAFT_HISTORY, draftOf(none)), draftOf(one));
    expect(draftBefore(history, { ...draftOf(one), expressions: draftOf(one).expressions })?.draft.spec).toBe(one);
    const shown = draftOf(one);
    expect(draftBefore(withStep(withStep(EMPTY_DRAFT_HISTORY, draftOf(none)), shown), shown)?.draft.spec).toBe(none);
  });

  it('keep the way the draft is shown and its target', () => {
    const history = withStep(EMPTY_DRAFT_HISTORY, draftOf(none));
    const draft: FeatureDraft = { ...draftOf(one), previewMode: 'ghost', target: 7 };
    expect(draftBefore(history, draft)?.draft).toMatchObject({ previewMode: 'ghost', target: 7, spec: none });
  });
});

describe('stepRecorder', () => {
  const [one, two] = [planar(1), planar(2)];

  it('takes a drag as one step, whatever it changes and however long it lasts', () => {
    const recorder = stepRecorder();
    expect(recorder.begins(one, two, 0, true)).toBe(true);
    expect(recorder.begins(two, one, 10 * TYPING_MS, true)).toBe(false);
    recorder.rest();
    expect(recorder.begins(one, two, 10 * TYPING_MS + 1, true)).toBe(true);
  });

  it('takes changes of the same parameters in quick succession as one step, and others each as one', () => {
    const recorder = stepRecorder();
    const extrude: Spec = { ...one };
    expect(recorder.begins(one, two, 0, false)).toBe(true);
    expect(recorder.begins(two, one, TYPING_MS - 1, false)).toBe(false);
    expect(recorder.begins(one, two, 2 * TYPING_MS, false)).toBe(true);
    // The same parameters by identity: the change of an expression, which is another change.
    expect(recorder.begins(extrude, extrude, 2 * TYPING_MS + 1, false)).toBe(true);
  });
});
