// The drags of the handle without a pointer: what is previewed, made and typed, and what happens where the kernel's
// answer comes after something else began.
import { settle } from '@purrametric/kernel-client/testing';
import { describe, expect, it } from 'vitest';

import type { Vec } from '../manipulator';
import { movedBy } from './handle-amounts';
import { createHandleMoves, type MoveStart } from './handle-moves';
import { face, openCage } from './subd.fixture';

/** A drag in the axes of the world about the centre of the first face. */
const START: MoveStart = { space: 'world', extrude: false, pivot: [50, 50, 0] };

/** A move up by a length. */
const up = (length: number) => movedBy([0, 0, 1], length, true);

/** The cage open with its first face selected, which edits leave selected, and the drags of its handle. */
async function ready() {
  const context = await openCage();
  context.kernel.leaves = [face(1)];
  context.app.actions.setSubdSelection([face(1)]);
  /** Where the handle stands: a test may move it. */
  const place: { at: Vec | null } = { at: [50, 50, 0] };
  const moves = createHandleMoves(context.app, context.ui, () => place.at);
  const heights = (type: 'editSubd' | 'previewSubd' | 'replaceSubdEdit') =>
    context.transport
      .requestsOf(type)
      .flatMap(({ ops }) => ops)
      .map((op) => (op.type === 'transform' && op.motion.type === 'translation' ? op.motion.offset[2] : null));
  return { ...context, place, moves, heights, shown: () => context.ui.getState().handleValue };
}

describe('the drags of the handle', () => {
  it('preview every amount and make the last one, once', async () => {
    const { moves, heights, shown } = await ready();
    moves.begin(START);
    for (const length of [1, 2, 3]) {
      moves.reach(up(length));
    }
    moves.release();
    await settle();
    expect(heights('previewSubd').at(0)).toBe(1);
    expect(heights('editSubd')).toEqual([3]);
    expect(shown()).toMatchObject({ value: 3, at: [50, 50, 0] });
  });

  it('are nothing without a beginning', async () => {
    const { moves, transport, shown } = await ready();
    const before = transport.requests.length;
    moves.reach(up(1));
    moves.release();
    moves.cancel();
    expect(transport.requests).toHaveLength(before);
    expect(shown()).toBeNull();
  });

  it('keep the number of the drag under way where the edit of the one before is answered later', async () => {
    const { moves, shown } = await ready();
    moves.begin(START);
    moves.reach(up(1));
    moves.release();
    moves.begin(START);
    moves.reach(up(7));
    await settle();
    expect(shown()).toMatchObject({ value: 7, apply: null });
  });

  it('move the number with the handle', async () => {
    const { moves, place, app, shown } = await ready();
    moves.begin(START);
    moves.reach(up(1));
    moves.release();
    await settle();
    place.at = [0, 0, 9];
    app.actions.setSubdHover([face(2)]);
    expect(shown()?.at).toEqual([0, 0, 9]);
  });

  it('take one number at a time, and keep the drag as it was where the kernel refuses it', async () => {
    const { moves, kernel, heights, shown } = await ready();
    moves.begin(START);
    moves.reach(up(1));
    moves.release();
    await settle();
    shown()?.apply?.(4);
    shown()?.apply?.(5);
    await settle();
    expect(heights('replaceSubdEdit')).toEqual([4]);
    kernel.refuse = { code: 'Cage.Test', elements: [], names: [], numbers: [] };
    shown()?.apply?.(6);
    await settle();
    expect(shown()?.value).toBe(4);
  });

  it('leave no number behind when they end', async () => {
    const { moves, shown } = await ready();
    moves.begin(START);
    moves.reach(up(1));
    moves.release();
    await settle();
    moves.dispose();
    expect(shown()).toBeNull();
  });
});
